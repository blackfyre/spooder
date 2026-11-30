package e2e

import (
	"fmt"
	"path/filepath"
	"sync"
	"testing"
	"time"

	"github.com/blackfyre/spooder/desktop/internal/link"
	"github.com/blackfyre/spooder/desktop/internal/protocol"
)

// frameCounter counts the frames of each type read from one of the robot's
// terminals.
type frameCounter struct {
	mu     sync.Mutex
	counts map[protocol.FrameType]int
	last   time.Time // the last byte read
}

// countFrames reads port until it closes, decoding and counting frames.
func countFrames(t *testing.T, path string) *frameCounter {
	t.Helper()
	port, err := link.Serial{}.Open(path)
	if err != nil {
		t.Fatal(err)
	}
	if err := port.SetReadTimeout(20 * time.Millisecond); err != nil {
		t.Fatal(err)
	}
	fc := &frameCounter{counts: map[protocol.FrameType]int{}}
	done := make(chan struct{})
	t.Cleanup(func() { port.Close(); <-done })
	go func() {
		defer close(done)
		var d protocol.Decoder
		buf := make([]byte, 512)
		for {
			n, err := port.Read(buf)
			if err != nil {
				return
			}
			if n == 0 {
				d.Idle()
				continue
			}
			fc.mu.Lock()
			fc.last = time.Now()
			for _, b := range buf[:n] {
				d.Push(b)
				for f, ok := d.Next(); ok; f, ok = d.Next() {
					fc.counts[f.Type]++
				}
			}
			fc.mu.Unlock()
		}
	}()
	return fc
}

// settled waits until nothing has been read for quiet, and returns the counts.
func (fc *frameCounter) settled(t *testing.T, quiet time.Duration) map[protocol.FrameType]int {
	t.Helper()
	deadline := time.Now().Add(5 * time.Second)
	for time.Now().Before(deadline) {
		fc.mu.Lock()
		idle := !fc.last.IsZero() && time.Since(fc.last) > quiet
		out := map[protocol.FrameType]int{}
		for k, v := range fc.counts {
			out[k] = v
		}
		fc.mu.Unlock()
		if idle {
			return out
		}
		time.Sleep(10 * time.Millisecond)
	}
	t.Fatal("the terminal never went quiet")
	return nil
}

// tickTime parses the robot time from a status or tick line.
func tickTime(t *testing.T, line string) uint32 {
	t.Helper()
	var ms uint32
	if _, err := fmt.Sscanf(line, "status t=%d", &ms); err == nil {
		return ms
	}
	if _, err := fmt.Sscanf(line, "tick t=%d", &ms); err == nil {
		return ms
	}
	t.Fatalf("no robot time in %q", line)
	return 0
}

// Spec virtual-robot, Timing modes, scenario Stepped: ten steps advance robot
// time by exactly 200 ms and send five telemetry, five diagnostics and five
// pose frames on each link.
func TestSteppedTenTicks(t *testing.T) {
	t.Parallel()
	bridge := filepath.Join(t.TempDir(), "bridge")
	r := StartRobot(t, "--stepped", "--bridge-pty", "--bridge-link", bridge)
	usb := countFrames(t, r.Link)
	uart := countFrames(t, bridge)
	time.Sleep(100 * time.Millisecond) // both terminals open before the first tick
	before := tickTime(t, r.Do("status"))
	after := tickTime(t, r.Do("step 10"))
	if d := after - before; d != 200 {
		t.Fatalf("robot time advanced %d ms over 10 steps, want 200", d)
	}
	for name, fc := range map[string]*frameCounter{"usb": usb, "bridge": uart} {
		got := fc.settled(t, 200*time.Millisecond)
		for _, ft := range []protocol.FrameType{protocol.TypeTelemetry, protocol.TypeDiagnostics, protocol.TypePose} {
			if got[ft] != 5 {
				t.Errorf("%s link: %d %s frames over 10 ticks, want 5 (all: %v)", name, got[ft], ft.Name(), got)
			}
		}
	}
}
