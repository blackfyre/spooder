package app

import (
	"bytes"
	"context"
	"errors"
	"net"
	"path/filepath"
	"strings"
	"sync"
	"testing"
	"time"

	"github.com/blackfyre/spooder/desktop/handheld/internal/recorder"
	"github.com/blackfyre/spooder/desktop/handheld/internal/recorder/recordertest"
	"github.com/blackfyre/spooder/desktop/handheld/internal/udplink"
	"github.com/blackfyre/spooder/desktop/internal/protocol"
	"github.com/blackfyre/spooder/desktop/internal/session"
	"github.com/blackfyre/spooder/desktop/internal/sessionlog"
)

const testLogDir = "/card/Spooder/logs"

func waitUntil(t *testing.T, what string, timeout time.Duration, cond func() bool) {
	t.Helper()
	for end := time.Now().Add(timeout); !cond(); {
		if time.Now().After(end) {
			t.Fatalf("timed out waiting for %s", what)
		}
		time.Sleep(2 * time.Millisecond)
	}
}

// logged gives the rig's app a session log on a fake card, its clock the
// rig's.
func (r *rig) logged() (*recordertest.FS, *recorder.Recorder) {
	r.t.Helper()
	fsys := recordertest.NewFS()
	r.t.Cleanup(fsys.Release)
	rec := recorder.Open(recorder.Options{Dir: testLogDir, FS: fsys, Clock: recordertest.NewClock(r.now)})
	waitUntil(r.t, "the log recording", time.Second, func() bool { return rec.Status().State == recorder.Recording })
	r.a.setRecorder(rec)
	r.a.clock = func() time.Time { return r.now }
	return fsys, rec
}

func logFile(rec *recorder.Recorder) string { return filepath.Join(testLogDir, rec.Status().Name) }

// readLog reads b as a log: its end and its records.
func readLog(t *testing.T, b []byte) (sessionlog.End, []sessionlog.Record) {
	t.Helper()
	rd, err := sessionlog.NewReader(bytes.NewReader(b))
	if err != nil {
		t.Fatalf("log refused: %v", err)
	}
	var recs []sessionlog.Record
	for {
		rec, ok := rd.Next()
		if !ok {
			return rd.End(), recs
		}
		recs = append(recs, rec)
	}
}

// eventNames is the log's events as "code" or "code:detail".
func eventNames(recs []sessionlog.Record) string {
	var out []string
	for _, r := range recs {
		if r.Kind != sessionlog.KindEvent {
			continue
		}
		s := r.Event.Code.String()
		switch r.Event.Code {
		case sessionlog.EventLeaveStarted:
			s += ":" + r.Event.Action.String()
		case sessionlog.EventLeaveEnded:
			s += ":" + r.Event.Action.String() + ":" + r.Event.Outcome.String()
		}
		out = append(out, s)
	}
	return strings.Join(out, " ")
}

// confirmSleep delivers two telemetry frames reporting Sleep and steps.
func (r *rig) confirmSleep() {
	r.robot(session.BodySleep, false)
	r.robot(session.BodySleep, false)
	r.step()
}

// Menu during a logged run: leave started, leave ended confirmed, then
// the log end at the session's close.
func TestLeaveRecorded(t *testing.T) {
	r := walking(t)
	fsys, rec := r.logged()
	pressed := r.now
	r.a.Press(ActionExit, r.now)
	r.step()
	r.confirmSleep()
	if !r.stop {
		t.Fatal("the run did not end")
	}
	if err := rec.Close(); err != nil {
		t.Fatal(err)
	}
	end, recs := readLog(t, fsys.Data(logFile(rec)))
	if got, want := eventNames(recs), "leave_started:exit leave_ended:exit:confirmed log_end"; end != sessionlog.EndClean || got != want {
		t.Fatalf("%v, events %q, want %q", end, got, want)
	}
	if ms := recs[0].TimeMs; ms != uint32(pressed.Sub(rec.Start())/time.Millisecond) {
		t.Fatalf("leave started at %d ms", ms)
	}
}

// A leave that times out is logged as timed out.
func TestLeaveTimeoutRecorded(t *testing.T) {
	r := walking(t)
	fsys, rec := r.logged()
	r.a.Press(ActionExit, r.now)
	for !r.stop {
		r.step()
	}
	_ = rec.Close()
	_, recs := readLog(t, fsys.Data(logFile(rec)))
	if got, want := eventNames(recs), "leave_started:exit leave_ended:exit:timed_out log_end"; got != want {
		t.Fatalf("events %q, want %q", got, want)
	}
}

// A suspend: the log is synced before the suspend script runs, and after
// the resume the same log goes on with a resumed event.
func TestSuspendSyncsAndResumeRecorded(t *testing.T) {
	r := walking(t)
	fsys, rec := r.logged()
	var atSuspend []byte
	r.run.onRun = func(cmd string) {
		if cmd == SuspendScript {
			atSuspend = fsys.Synced(logFile(rec))
		}
	}
	r.a.Press(ActionSuspend, r.now)
	r.step()
	r.confirmSleep()
	if r.stop || r.a.State() != Driving {
		t.Fatal("not driving after the resume")
	}
	if _, recs := readLog(t, atSuspend); eventNames(recs) != "leave_started:suspend leave_ended:suspend:confirmed" {
		t.Fatalf("synced when the suspend script ran: %q", eventNames(recs))
	}
	_ = rec.Close()
	end, recs := readLog(t, fsys.Data(logFile(rec)))
	if got, want := eventNames(recs), "leave_started:suspend leave_ended:suspend:confirmed resumed log_end"; end != sessionlog.EndClean || got != want {
		t.Fatalf("%v, events %q, want %q", end, got, want)
	}
}

// wlan0 leaving the run's network and rejoining it are logged once each.
func TestNetworkEventsRecorded(t *testing.T) {
	r := walking(t)
	r.onDevice()
	fsys, rec := r.logged()
	r.sample(iwOn("spooder-drive-1a2b"), false)
	r.steps(2)
	r.sample(iwOn("Home WiFi"), false)
	r.steps(2)
	r.sample("Not connected.\n", false)
	r.steps(2)
	r.sample(iwOn("spooder-drive-1a2b"), false)
	r.steps(2)
	_ = rec.Close()
	_, recs := readLog(t, fsys.Data(logFile(rec)))
	if got, want := eventNames(recs), "network_lost network_regained log_end"; got != want {
		t.Fatalf("events %q, want %q", got, want)
	}
}

// A healthy power-off: power saving restored, then the log closed, then
// the power-off command, so the log on the card ends cleanly.
func TestPowerOffClosesTheLog(t *testing.T) {
	r := walking(t)
	fsys, rec := r.logged()
	var atPowerOff []byte
	var ranBefore string
	r.run.onRun = func(cmd string) {
		if cmd == PowerOffCommand {
			atPowerOff = fsys.Synced(logFile(rec))
			ranBefore = r.run.log()
		}
	}
	r.a.Press(ActionPowerOff, r.now)
	r.step()
	r.confirmSleep()
	if !r.stop || r.a.Ended() != ActionPowerOff {
		t.Fatal("no power-off")
	}
	end, recs := readLog(t, atPowerOff)
	if got, want := eventNames(recs), "leave_started:power_off leave_ended:power_off:confirmed log_end"; end != sessionlog.EndClean || got != want {
		t.Fatalf("on the card at the power-off: %v, %q; want ended cleanly, %q", end, got, want)
	}
	if !strings.HasSuffix(ranBefore, "iw dev wlan0 set power_save on\n"+PowerOffCommand) {
		t.Fatalf("ran\n%s", ranBefore)
	}
	began := time.Now()
	if err := rec.Close(); err != nil || time.Since(began) > 20*time.Millisecond {
		t.Fatal("the session's close after the power-off did not return at once")
	}
}

// timedRunner records when commands ran, relative to a mark.
type timedRunner struct {
	mu   sync.Mutex
	mark time.Time
	at   map[string]time.Duration
}

func (tr *timedRunner) hook(cmd string) {
	tr.mu.Lock()
	defer tr.mu.Unlock()
	if tr.at == nil {
		tr.at = map[string]time.Duration{}
	}
	if !tr.mark.IsZero() {
		tr.at[cmd] = time.Since(tr.mark)
	}
}

func (tr *timedRunner) start() {
	tr.mu.Lock()
	tr.mark = time.Now()
	tr.mu.Unlock()
}

func (tr *timedRunner) after(cmd string) (time.Duration, bool) {
	tr.mu.Lock()
	defer tr.mu.Unlock()
	d, ok := tr.at[cmd]
	return d, ok
}

// A card holding the sync for 2 s at a suspend: the suspend script runs
// 1.0 to 1.2 s after Sleep is confirmed, the run resumes, and once the
// sync completes the log holds the sync timed out event before the
// resumed event.
func TestStalledSyncAtSuspend(t *testing.T) {
	r := walking(t)
	fsys, rec := r.logged()
	fsys.SetSyncDelay(2 * time.Second)
	tr := &timedRunner{}
	r.run.onRun = tr.hook
	r.a.Press(ActionSuspend, r.now)
	r.step()
	r.robot(session.BodySleep, false)
	r.robot(session.BodySleep, false)
	tr.start()
	r.step() // confirms; the suspend and the resume run here
	d, ok := tr.after(SuspendScript)
	if !ok || d < recorder.Bound || d > 1200*time.Millisecond {
		t.Fatalf("suspend script %v after the confirmation (ran %v), want 1.0 to 1.2 s", d, ok)
	}
	if r.stop || r.a.State() != Driving {
		t.Fatal("no resume after the suspend")
	}
	fsys.SetSyncDelay(0)
	waitUntil(t, "the stalled sync to return", 2*time.Second, func() bool {
		_, recs := readLog(t, fsys.Synced(logFile(rec)))
		return strings.Contains(eventNames(recs), "leave_ended")
	})
	if err := rec.Close(); err != nil {
		t.Fatal(err)
	}
	end, recs := readLog(t, fsys.Data(logFile(rec)))
	if got, want := eventNames(recs), "leave_started:suspend leave_ended:suspend:confirmed sync_timed_out resumed log_end"; end != sessionlog.EndClean || got != want {
		t.Fatalf("%v, events %q, want %q", end, got, want)
	}
	for _, x := range recs {
		if x.Event.Code == sessionlog.EventSyncTimedOut && (x.Event.WaitedMs < 1000 || x.Event.WaitedMs > 1200) {
			t.Fatalf("waited %d ms", x.Event.WaitedMs)
		}
	}
}

// A card holding the sync for 2 s at a power-off: the power-off runs 1.0
// to 1.2 s after Sleep is confirmed, after power saving is restored, no
// resume follows, nothing is enqueued after the timeout, and the log as
// synced when the power-off runs reads as cut off, holding the records
// synced before the stall, with no log end.
func TestStalledCloseAtPowerOff(t *testing.T) {
	r := walking(t)
	fsys, rec := r.logged()
	r.a.Record(sessionlog.Event{Code: sessionlog.EventGestureAccepted, Gesture: 1}, r.now)
	if err := rec.Sync(); err != nil {
		t.Fatal(err)
	}
	fsys.SetSyncDelay(2 * time.Second)
	tr := &timedRunner{}
	var atPowerOff []byte
	r.run.onRun = func(cmd string) {
		tr.hook(cmd)
		if cmd == PowerOffCommand {
			atPowerOff = fsys.Synced(logFile(rec))
			// After the timeout: handed over, never written.
			r.a.Record(sessionlog.Event{Code: sessionlog.EventGestureRefused, Gesture: 2}, r.now)
		}
	}
	r.a.Press(ActionPowerOff, r.now)
	r.step()
	r.robot(session.BodySleep, true)
	r.robot(session.BodySleep, true)
	tr.start()
	r.step()
	restore, _ := tr.after("iw dev wlan0 set power_save on")
	off, ok := tr.after(PowerOffCommand)
	if !ok || off < recorder.Bound || off > 1200*time.Millisecond || restore > 100*time.Millisecond {
		t.Fatalf("restore after %v, power-off after %v; want the restore at once, the power-off 1.0 to 1.2 s after the confirmation", restore, off)
	}
	if !r.stop || r.a.Ended() != ActionPowerOff || strings.Contains(r.run.log(), SuspendScript) {
		t.Fatal("not a power-off, or a resume followed")
	}
	end, recs := readLog(t, atPowerOff)
	if end != sessionlog.EndCutOff || eventNames(recs) != "gesture_accepted" {
		t.Fatalf("on the card at the power-off: %v, %q; want cut off after the synced records", end, eventNames(recs))
	}
	// The abandoned writer finishes once the card does: the log end is
	// the last record, and nothing handed over after the timeout follows.
	waitUntil(t, "the abandoned writer", 3*time.Second, func() bool {
		e, _ := readLog(t, fsys.Synced(logFile(rec)))
		return e == sessionlog.EndClean
	})
	_, recs = readLog(t, fsys.Data(logFile(rec)))
	if got, want := eventNames(recs), "gesture_accepted leave_started:power_off leave_ended:power_off:confirmed log_end"; got != want {
		t.Fatalf("events %q, want %q", got, want)
	}
}

// The quality is logged once a second while the session runs, through the
// shipped wiring: --log-dir, Start, Run and Close.
func TestSessionLogsQualityOnceASecond(t *testing.T) {
	bridge, err := net.ListenUDP("udp4", &net.UDPAddr{IP: net.IPv4(127, 0, 0, 1)})
	if err != nil {
		t.Fatal(err)
	}
	defer bridge.Close()
	cfg, err := ParseFlags([]string{"--addr", bridge.LocalAddr().String(), "--log-dir", testLogDir}, &strings.Builder{})
	if err != nil {
		t.Fatal(err)
	}
	fsys := recordertest.NewFS()
	t.Cleanup(fsys.Release)
	s, err := Start(context.Background(), cfg, System{Runner: refusingRunner{t}, LogFS: fsys})
	if err != nil {
		t.Fatal(err)
	}
	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan error, 1)
	go func() { done <- s.Run(ctx) }()
	time.Sleep(2600 * time.Millisecond)
	cancel()
	<-done
	if err := s.Close(); err != nil {
		t.Fatal(err)
	}
	names := fsys.Names(testLogDir)
	if len(names) != 2 || names[1] != "handheld-000001.splog" {
		t.Fatalf("files %v", names)
	}
	end, recs := readLog(t, fsys.Data(filepath.Join(testLogDir, names[1])))
	var q []sessionlog.Record
	sent := 0
	for _, x := range recs {
		switch x.Kind {
		case sessionlog.KindQuality:
			q = append(q, x)
		case sessionlog.KindSentFrame:
			sent++
			if x.Frame.Type != protocol.TypeCommand {
				t.Fatalf("sent a %v frame", x.Frame.Type)
			}
		}
	}
	if end != sessionlog.EndClean || len(q) != 2 || sent < 100 {
		t.Fatalf("%v, %d quality records, %d sent frames; want ended cleanly, 2 and over 100", end, len(q), sent)
	}
	if gap := q[1].TimeMs - q[0].TimeMs; gap < 900 || gap > 1100 || q[0].TimeMs < 900 || q[0].TimeMs > 1100 {
		t.Fatalf("quality at %d and %d ms, want once a second", q[0].TimeMs, q[1].TimeMs)
	}
	if q[1].Quality.Sent <= q[0].Quality.Sent || q[1].Quality.SignalKnown {
		t.Fatalf("quality %+v then %+v", q[0].Quality, q[1].Quality)
	}
}

// No log off the device without --log-dir, and none with logging off.
func TestNoLogWithoutLogDirOrWhenOff(t *testing.T) {
	fsys := recordertest.NewFS()
	if d := logDir(Config{Addr: "127.0.0.1:9"}, System{LogFS: fsys}); d != "" {
		t.Fatalf("log folder %q off the device without --log-dir", d)
	}
	if d := logDir(Config{Device: true}, System{LogFS: fsys}); d != "/mnt/SDCARD/Spooder/logs" {
		t.Fatalf("on the device: %q", d)
	}
	pak := t.TempDir()
	if err := recorder.SettingIn(pak).Save(false); err != nil {
		t.Fatal(err)
	}
	if d := logDir(Config{Device: true, LogDir: "/x"}, System{LogFS: fsys, PakDir: pak}); d != "" {
		t.Fatalf("log folder %q with logging off", d)
	}
}

// The settings screen's log folder does not depend on logging being on.
func TestLogFolder(t *testing.T) {
	for _, c := range []struct {
		cfg  Config
		env  string
		want string
	}{
		{Config{Addr: "127.0.0.1:9"}, "", ""},
		{Config{Addr: "127.0.0.1:9", LogDir: "/tmp/l"}, "", "/tmp/l"},
		{Config{Device: true}, "", "/mnt/SDCARD/Spooder/logs"},
		{Config{Device: true}, "/mnt/card2", "/mnt/card2/Spooder/logs"},
		{Config{Device: true, LogDir: "/x"}, "/mnt/card2", "/x"},
	} {
		getenv := func(string) string { return c.env }
		if got := LogFolder(c.cfg, getenv); got != c.want {
			t.Errorf("%+v, SDCARD_PATH %q: %q, want %q", c.cfg, c.env, got, c.want)
		}
	}
}

// The drive screen's model carries the log's state: closed (no chip) while
// logging is off, recording with its name once the file is open.
func TestScreenShowsTheLogState(t *testing.T) {
	r := newRig(t)
	if st := r.a.Screen(r.now).Log; st.State != recorder.Closed {
		t.Fatalf("logging off: %+v", st)
	}
	_, rec := r.logged()
	if st := r.a.Screen(r.now).Log; st.State != recorder.Recording || st.Name != rec.Status().Name || st.Name == "" {
		t.Fatalf("logging: %+v", st)
	}
}

// A session closed before it runs sends nothing and opens no log.
func TestSessionClosedBeforeRunOpensNoLog(t *testing.T) {
	bridge, err := net.ListenUDP("udp4", &net.UDPAddr{IP: net.IPv4(127, 0, 0, 1)})
	if err != nil {
		t.Fatal(err)
	}
	defer bridge.Close()
	fsys := recordertest.NewFS()
	t.Cleanup(fsys.Release)
	s, err := Start(context.Background(), Config{Addr: bridge.LocalAddr().String(), LogDir: testLogDir}, System{Runner: refusingRunner{t}, LogFS: fsys})
	if err != nil {
		t.Fatal(err)
	}
	if err := s.Close(); err != nil {
		t.Fatal(err)
	}
	if err := s.Run(context.Background()); err != nil {
		t.Fatal(err)
	}
	if s.App.Recorder() != nil || len(fsys.Ops()) != 0 {
		t.Fatalf("a log opened after the close: %v", fsys.Ops())
	}
	_ = bridge.SetReadDeadline(time.Now().Add(300 * time.Millisecond))
	if _, _, err := bridge.ReadFromUDP(make([]byte, 64)); err == nil {
		t.Fatal("a datagram sent after the close")
	}
}

// Run and Close starting together (the signal backstop's close racing the
// run's start): under -race no unsynchronised access to the link, and a
// log either never opens or is closed by the close.
func TestSessionRunAndCloseTogether(t *testing.T) {
	bridge, err := net.ListenUDP("udp4", &net.UDPAddr{IP: net.IPv4(127, 0, 0, 1)})
	if err != nil {
		t.Fatal(err)
	}
	defer bridge.Close()
	for i := 0; i < 20; i++ {
		fsys := recordertest.NewFS()
		s, err := Start(context.Background(), Config{Addr: bridge.LocalAddr().String(), LogDir: testLogDir}, System{Runner: refusingRunner{t}, LogFS: fsys})
		if err != nil {
			t.Fatal(err)
		}
		ctx, cancel := context.WithCancel(context.Background())
		done := make(chan error, 1)
		go func() { done <- s.Run(ctx) }()
		closed := make(chan error, 1)
		go func() { closed <- s.Close() }()
		if err := <-closed; err != nil {
			t.Fatal(err)
		}
		cancel()
		if err := <-done; err != nil {
			t.Fatal(err)
		}
		if rec := s.App.Recorder(); rec != nil && rec.Status().State != recorder.Closed {
			t.Fatalf("round %d: the log is %v after the close", i, rec.Status().State)
		}
		fsys.Release()
	}
}

// The session's close restores WiFi power saving before it closes the
// log, and returns within 1.2 s on a card whose writes block 10 s.
func TestSessionCloseRestoresFirstAndIsBounded(t *testing.T) {
	run := &fakeRunner{link: iwOn("spooder-drive-1a2b")}
	fsys := recordertest.NewFS()
	t.Cleanup(fsys.Release)
	sys := System{
		Runner:   run,
		Addrs:    func(string) ([]net.IP, error) { return []net.IP{net.ParseIP("192.168.4.2")}, nil },
		ReadFile: func(string) ([]byte, error) { return []byte(" wlan0: 0000   70.  -52.  -256 0 0 0 0 0 0\n"), nil },
		LogFS:    fsys,
	}
	s, err := Start(context.Background(), Config{Device: true, Addr: "127.0.0.1:9", LogDir: testLogDir}, sys)
	if err != nil {
		t.Fatal(err)
	}
	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan error, 1)
	go func() { done <- s.Run(ctx) }()
	waitUntil(t, "the log recording", time.Second, func() bool {
		rec := s.App.Recorder()
		return rec != nil && rec.Status().State == recorder.Recording
	})
	cancel()
	<-done
	fsys.SetWriteDelay(10 * time.Second)
	rec := s.App.Recorder()
	var restoredWhile recorder.State = -1
	var restoredAfter time.Duration
	began := time.Now()
	run.onRun = func(cmd string) {
		if cmd == "iw dev wlan0 set power_save on" {
			restoredWhile, restoredAfter = rec.Status().State, time.Since(began)
		}
	}
	err = s.Close()
	if d := time.Since(began); d > 1200*time.Millisecond || !errors.Is(err, recorder.ErrTimedOut) {
		t.Fatalf("close took %v (%v), want a timeout within 1.2 s", d, err)
	}
	if restoredWhile != recorder.Recording || restoredAfter > 100*time.Millisecond {
		t.Fatalf("power saving restored with the log %v, %v after the close began; want before the log's close, at once", restoredWhile, restoredAfter)
	}
}

// A card that takes no record while the session drives (scenario "Card
// stalls", scaled down): command frames go on leaving every 20 ms while
// the robot's frames overflow the log's queue, and once the card takes
// records again the log holds a records dropped event with the count.
func TestCardStallKeepsSending(t *testing.T) {
	bridge, err := net.ListenUDP("udp4", &net.UDPAddr{IP: net.IPv4(127, 0, 0, 1)})
	if err != nil {
		t.Fatal(err)
	}
	defer bridge.Close()
	cfg, err := ParseFlags([]string{"--addr", bridge.LocalAddr().String(), "--log-dir", testLogDir}, &strings.Builder{})
	if err != nil {
		t.Fatal(err)
	}
	fsys := recordertest.NewFS()
	t.Cleanup(fsys.Release)
	s, err := Start(context.Background(), cfg, System{Runner: refusingRunner{t}, LogFS: fsys})
	if err != nil {
		t.Fatal(err)
	}
	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan error, 1)
	go func() { done <- s.Run(ctx) }()
	waitUntil(t, "the log recording", time.Second, func() bool {
		rec := s.App.Recorder()
		return rec != nil && rec.Status().State == recorder.Recording
	})
	fsys.SetWriteDelay(time.Hour) // the card stalls, until Release

	// The first command frame gives the handheld's address; then the robot
	// floods it with telemetry while the bridge times the command frames.
	buf := make([]byte, 2048)
	_ = bridge.SetReadDeadline(time.Now().Add(2 * time.Second))
	_, handheld, err := bridge.ReadFromUDP(buf)
	if err != nil {
		t.Fatal("no command frame:", err)
	}
	const stall = 1500 * time.Millisecond
	flooded := make(chan int, 1)
	go func() {
		n := 0
		for end := time.Now().Add(stall); time.Now().Before(end); n++ {
			_, _ = bridge.WriteToUDP(protocol.EncodeTelemetry(protocol.Telemetry{BodyMode: 2}, uint8(n)), handheld)
			if n%4 == 3 { // a few thousand a second: overflows the queue, leaves the sender CPU
				time.Sleep(time.Millisecond)
			}
		}
		flooded <- n
	}()
	var arrivals []time.Time
	for end := time.Now().Add(stall); time.Now().Before(end); {
		_ = bridge.SetReadDeadline(end)
		_, from, err := bridge.ReadFromUDP(buf)
		if err != nil {
			break
		}
		if from.String() == handheld.String() { // only command frames come from it
			arrivals = append(arrivals, time.Now())
		}
	}
	robotFrames := <-flooded
	if robotFrames <= recorder.QueueSize {
		t.Fatalf("only %d robot frames sent: the queue did not overflow", robotFrames)
	}
	if want := int(stall / udplink.Period * 8 / 10); len(arrivals) < want {
		t.Fatalf("%d command frames during a %v stall, want at least %d", len(arrivals), stall, want)
	}
	for i := 1; i < len(arrivals); i++ {
		if gap := arrivals[i].Sub(arrivals[i-1]); gap > 100*time.Millisecond {
			t.Fatalf("command frames %v apart during the stall", gap)
		}
	}
	fsys.SetWriteDelay(0)
	fsys.Release()
	cancel()
	<-done
	if err := s.Close(); err != nil {
		t.Fatal(err)
	}
	names := fsys.Names(testLogDir)
	end, recs := readLog(t, fsys.Data(filepath.Join(testLogDir, names[len(names)-1])))
	dropped := uint32(0)
	for _, x := range recs {
		if x.Kind == sessionlog.KindEvent && x.Event.Code == sessionlog.EventRecordsDropped {
			dropped += x.Event.Count
		}
	}
	if end != sessionlog.EndClean || dropped == 0 {
		t.Fatalf("%v with %d records dropped counted; want ended cleanly with the drops counted", end, dropped)
	}
}
