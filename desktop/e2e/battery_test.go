package e2e

import (
	"sync"
	"testing"
	"time"

	"github.com/blackfyre/spooder/desktop/internal/link"
	"github.com/blackfyre/spooder/desktop/internal/protocol"
	"github.com/blackfyre/spooder/desktop/internal/session"
)

// faultLowBattery is fault bit 7 (protection::LOW_BATTERY).
const faultLowBattery uint16 = 1 << 7

// steppedDriver controls a stepped virtual robot on its USB terminal: it
// sends a command frame before every few ticks (well within the link-gap
// time) and keeps the latest telemetry.
type steppedDriver struct {
	t    *testing.T
	r    *Robot
	port link.Port
	seq  uint8
	cmd  protocol.Command
	// ticks stepped in all: telemetry goes out every second tick, so at
	// least ticks/2 frames have been sent once a step has answered.
	ticks int

	mu    sync.Mutex
	tel   protocol.Telemetry
	count int       // telemetry frames decoded
	last  time.Time // the last byte read
}

// ticksPerFrame is how many ticks run between command frames: 100 ms, under
// the 200 ms link gap.
const ticksPerFrame = 5

func driveStepped(t *testing.T, r *Robot) *steppedDriver {
	t.Helper()
	port, err := link.Serial{}.Open(r.Link)
	if err != nil {
		t.Fatal(err)
	}
	if err := port.SetReadTimeout(20 * time.Millisecond); err != nil {
		t.Fatal(err)
	}
	d := &steppedDriver{t: t, r: r, port: port}
	done := make(chan struct{})
	t.Cleanup(func() { port.Close(); <-done })
	go func() {
		defer close(done)
		var dec protocol.Decoder
		buf := make([]byte, 512)
		for {
			n, err := port.Read(buf)
			if err != nil {
				return
			}
			if n == 0 {
				dec.Idle()
				continue
			}
			d.mu.Lock()
			d.last = time.Now()
			for _, b := range buf[:n] {
				dec.Push(b)
				for f, ok := dec.Next(); ok; f, ok = dec.Next() {
					if f.Type == protocol.TypeTelemetry {
						d.tel = f.Telemetry
						d.count++
					}
				}
			}
			d.mu.Unlock()
		}
	}()
	time.Sleep(100 * time.Millisecond) // the terminal open before the first tick
	return d
}

// run sends the current command and steps the robot, n ticks in all (a
// multiple of ticksPerFrame).
func (d *steppedDriver) run(n int) {
	d.t.Helper()
	for done := 0; done < n; done += ticksPerFrame {
		if _, err := d.port.Write(protocol.EncodeCommand(d.cmd, d.seq)); err != nil {
			d.t.Fatal(err)
		}
		d.seq++
		d.r.Do("step 5")
		d.ticks += ticksPerFrame
	}
}

// telemetry waits until the telemetry of the ticks stepped so far has been
// decoded and the terminal is quiet, and returns the latest: the state after
// the last step. Every frame decoded, or, should the terminal have dropped
// some under backpressure, half a second without a byte (the robot flushes
// its backlog while it waits for commands).
func (d *steppedDriver) telemetry() protocol.Telemetry {
	d.t.Helper()
	deadline := time.Now().Add(5 * time.Second)
	for time.Now().Before(deadline) {
		d.mu.Lock()
		quiet := time.Since(d.last)
		idle := d.count > 0 && quiet > 50*time.Millisecond && (d.count >= d.ticks/2 || quiet > 500*time.Millisecond)
		tel := d.tel
		d.mu.Unlock()
		if idle {
			return tel
		}
		time.Sleep(10 * time.Millisecond)
	}
	d.t.Fatal("no telemetry, or the terminal never went quiet")
	return protocol.Telemetry{}
}

// Spec virtual-robot, Simulated battery, scenarios Shutdown and Recovery in
// the virtual robot, in robot time: walking with the simulated 2S pack
// lowered to 6.9 V latches the low-battery fault within 6 s (300 ticks: the
// 1 s average, then the 5 s debounce) and the body sleeps, with the fault
// and the battery-low flag in telemetry; at 8.0 V a clear ends the warning
// and clears the fault, and the body stays asleep until a new request.
func TestSteppedLowBatteryShutdownAndRecovery(t *testing.T) {
	t.Parallel()
	r := StartRobot(t, "--stepped")
	d := driveStepped(t, r)
	d.cmd = protocol.Command{Mode: uint8(session.RequestWalk), TranslateY: 100, Height: 50, Speed: 44,
		Flags: protocol.FlagControllerConnected, ModeRequestCounter: 1}
	for i := 0; ; i++ {
		d.run(50)
		if tel := d.telemetry(); session.BodyMode(tel.BodyMode) == session.BodyWalk && tel.Flags&protocol.TelemetryBodyStopped == 0 {
			if tel.BatteryMv != 8200 || tel.SensorsAvailable&protocol.SensorBattery == 0 {
				t.Fatalf("battery %d mV, sensors %#x: want the charged 8.2 V pack", tel.BatteryMv, tel.SensorsAvailable)
			}
			break
		}
		if i == 10 {
			t.Fatalf("not walking after 10 s: %+v", d.telemetry())
		}
	}

	r.Do("battery 6.9")
	// The debounce alone takes 5 s (250 ticks).
	d.run(250)
	if tel := d.telemetry(); tel.Faults&faultLowBattery != 0 {
		t.Fatalf("the fault latched within 5 s of the pack lowered: %+v", tel)
	}
	d.run(50)
	tel := d.telemetry()
	if tel.Faults&faultLowBattery == 0 || tel.Flags&protocol.TelemetryBatteryLow == 0 ||
		session.BodyMode(tel.BodyMode) != session.BodySleep || tel.BatteryMv != 6900 {
		t.Fatalf("6 s after the pack lowered: faults %#x, flags %#x, body %d, battery %d mV; want fault bit 7, the flag, Sleep",
			tel.Faults, tel.Flags, tel.BodyMode, tel.BatteryMv)
	}
	if tel.Flags&protocol.TelemetryBodyStopped != 0 {
		t.Fatal("the low-battery fault stopped the body: it should only force Sleep")
	}

	r.Do("battery 8.0")
	d.run(60) // the 1 s average past the restore voltage
	d.cmd.ClearCounter++
	d.run(10)
	tel = d.telemetry()
	if tel.Faults != 0 || tel.Flags&protocol.TelemetryBatteryLow != 0 {
		t.Fatalf("after 8.0 V and a clear: faults %#x, flags %#x; want both clear", tel.Faults, tel.Flags)
	}
	d.run(100)
	if tel = d.telemetry(); session.BodyMode(tel.BodyMode) != session.BodySleep {
		t.Fatalf("body %d after the clear, want asleep until a new request", tel.BodyMode)
	}
	d.cmd.Mode = uint8(session.RequestStand)
	d.cmd.TranslateY = 0
	d.cmd.ModeRequestCounter++
	d.run(100)
	if tel = d.telemetry(); session.BodyMode(tel.BodyMode) != session.BodyStand {
		t.Fatalf("body %d after a new Stand request, want Stand", tel.BodyMode)
	}

	// The measurement absent: battery protection off, no battery reported.
	r.Do("battery absent")
	d.run(10)
	if tel = d.telemetry(); tel.SensorsAvailable&protocol.SensorBattery != 0 || tel.BatteryMv != 0 {
		t.Fatalf("battery absent: sensors %#x, battery %d mV", tel.SensorsAvailable, tel.BatteryMv)
	}
}
