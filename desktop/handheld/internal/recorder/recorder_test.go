package recorder_test

import (
	"bytes"
	"errors"
	"io/fs"
	"os"
	"path/filepath"
	"strings"
	"syscall"
	"testing"
	"time"

	"github.com/blackfyre/spooder/desktop/handheld/internal/recorder"
	"github.com/blackfyre/spooder/desktop/handheld/internal/recorder/recordertest"
	"github.com/blackfyre/spooder/desktop/internal/protocol"
	"github.com/blackfyre/spooder/desktop/internal/sessionlog"
)

const dir = "/card/Spooder/logs"

var t0 = time.Date(2026, 11, 30, 12, 0, 0, 0, time.UTC)

// waitFor polls cond until it holds, failing after timeout.
func waitFor(t *testing.T, what string, timeout time.Duration, cond func() bool) {
	t.Helper()
	for end := time.Now().Add(timeout); !cond(); {
		if time.Now().After(end) {
			t.Fatalf("timed out waiting for %s", what)
		}
		time.Sleep(2 * time.Millisecond)
	}
}

type fixture struct {
	t     *testing.T
	fs    *recordertest.FS
	clock *recordertest.Clock
	r     *recorder.Recorder
}

func newFixture(t *testing.T) *fixture {
	f := &fixture{t: t, fs: recordertest.NewFS(), clock: recordertest.NewClock(t0)}
	t.Cleanup(f.fs.Release)
	return f
}

func (f *fixture) open() *recorder.Recorder {
	f.r = recorder.Open(recorder.Options{Dir: dir, FS: f.fs, Clock: f.clock, Identity: "test-id"})
	return f.r
}

func (f *fixture) recording() {
	f.t.Helper()
	waitFor(f.t, "recording", time.Second, func() bool { return f.r.Status().State == recorder.Recording })
}

func (f *fixture) path() string { return filepath.Join(dir, f.r.Status().Name) }

// read reads b as a log, returning the reader and its records.
func read(t *testing.T, b []byte) (*sessionlog.Reader, []sessionlog.Record) {
	t.Helper()
	rd, err := sessionlog.NewReader(bytes.NewReader(b))
	if err != nil {
		t.Fatalf("log refused: %v", err)
	}
	var recs []sessionlog.Record
	for {
		rec, ok := rd.Next()
		if !ok {
			break
		}
		recs = append(recs, rec)
	}
	return rd, recs
}

func telemetry(seq uint8) []byte {
	return protocol.EncodeTelemetry(protocol.Telemetry{VoltageMv: 7400}, seq)
}

func TestDeviceDir(t *testing.T) {
	if got := recorder.DeviceDir(nil); got != "/mnt/SDCARD/Spooder/logs" {
		t.Errorf("without SDCARD_PATH: %s", got)
	}
	env := func(k string) string {
		if k == "SDCARD_PATH" {
			return "/media/card"
		}
		return ""
	}
	if got := recorder.DeviceDir(env); got != "/media/card/Spooder/logs" {
		t.Errorf("with SDCARD_PATH: %s", got)
	}
}

func TestParseLogName(t *testing.T) {
	for name, want := range map[string]int{
		"handheld-000041.splog": 41, "HANDHELD-000050.SPLOG": 50, "Handheld-999999.Splog": 999999,
		"bridge-000412.splog": -1, "handheld-00041.splog": -1, "handheld-0000a1.splog": -1,
		"handheld-000041.splog.tmp": -1, "counter": -1, "notes.txt": -1,
	} {
		n, ok := recorder.ParseLogName(name)
		if (want < 0) == ok || (ok && int(n) != want) {
			t.Errorf("%s: %d %v, want %d", name, n, ok, want)
		}
	}
	if got := recorder.LogName(42); got != "handheld-000042.splog" {
		t.Errorf("LogName(42) = %s", got)
	}
}

// One session, one file: the next counter after the kept one and the
// highest log, created with O_EXCL, the counter kept through a temporary
// file and a rename, the folder synced, the header read back.
func TestCounterRuleAndCreate(t *testing.T) {
	f := newFixture(t)
	f.fs.AddFile(dir+"/handheld-000041.splog", []byte("x"))
	f.fs.AddFile(dir+"/counter", []byte("39\n"))
	f.open()
	f.recording()
	if got := f.r.Status().Name; got != "handheld-000042.splog" {
		t.Fatalf("log %s, want handheld-000042.splog", got)
	}
	if got := string(f.fs.Data(dir + "/counter")); got != "42\n" {
		t.Fatalf("counter %q, want 42", got)
	}
	ops := strings.Join(f.fs.Ops(), "\n")
	for _, want := range []string{
		"create " + dir + "/handheld-000042.splog excl",
		"create " + dir + "/counter.tmp\nwrite " + dir + "/counter.tmp 3\nsync " + dir + "/counter.tmp\nclose " + dir + "/counter.tmp\nrename " + dir + "/counter.tmp " + dir + "/counter\nsyncdir " + dir,
	} {
		if !strings.Contains(ops, want) {
			t.Fatalf("ops\n%s\nmissing\n%s", ops, want)
		}
	}
	if strings.Index(ops, "syncdir") < strings.Index(ops, "excl") {
		t.Fatal("folder synced before the create")
	}
	if err := f.r.Close(); err != nil {
		t.Fatal(err)
	}
	rd, recs := read(t, f.fs.Data(f.path()))
	h := rd.Header()
	if h.Writer != sessionlog.WriterHandheld || h.Counter != 42 || h.ProtocolVersion != protocol.Version ||
		!h.WallClockKnown || h.WallClockMs != uint64(t0.UnixMilli()) || h.Identity != "test-id" {
		t.Fatalf("header %+v", h)
	}
	if rd.End() != sessionlog.EndClean || len(recs) != 1 || recs[0].Event.Code != sessionlog.EventLogEnd {
		t.Fatalf("end %v, records %+v", rd.End(), recs)
	}
}

// A kept counter past six digits, or the last name taken, ends the
// numbers: no log, never a number wrapped back to a low one.
func TestCounterUsedUp(t *testing.T) {
	for _, kept := range []string{"4294967295", "999999"} {
		f := newFixture(t)
		f.fs.AddFile(dir+"/counter", []byte(kept))
		f.open()
		waitFor(t, "stopped", time.Second, func() bool { return f.r.Status().State == recorder.Stopped })
		if st := f.r.Status(); st.Reason != "log numbers used up" {
			t.Fatalf("counter %s: status %+v", kept, st)
		}
		if names := f.fs.Names(dir); len(names) != 1 {
			t.Fatalf("counter %s: files %v", kept, names)
		}
	}
	f := newFixture(t)
	f.fs.AddFile(dir+"/counter", []byte("999998"))
	f.open()
	f.recording()
	if got := f.r.Status().Name; got != "handheld-999999.splog" {
		t.Fatalf("log %s, want handheld-999999.splog", got)
	}
	_ = f.r.Close()
}

// Names count without regard to case, and a bridge's logs do not count.
func TestCounterIgnoresCaseAndBridgeLogs(t *testing.T) {
	f := newFixture(t)
	f.fs.AddFile(dir+"/HANDHELD-000050.splog", nil)
	f.fs.AddFile(dir+"/bridge-000412.splog", nil)
	f.fs.AddFile(dir+"/counter", []byte("12"))
	f.open()
	f.recording()
	if got := f.r.Status().Name; got != "handheld-000051.splog" {
		t.Fatalf("log %s, want handheld-000051.splog", got)
	}
	_ = f.r.Close()
}

// A name taken at the create (made after the folder was read) is skipped;
// after 16 taken in a row there is no log, and the status says why.
func TestNameTakenAtCreate(t *testing.T) {
	f := newFixture(t)
	f.fs.AddFile(dir+"/handheld-000050.splog", nil)
	f.fs.SetCreateHook(func(name string, excl bool) error {
		if excl && strings.HasSuffix(name, "handheld-000051.splog") {
			return &fs.PathError{Op: "open", Path: name, Err: syscall.EEXIST}
		}
		return nil
	})
	f.open()
	f.recording()
	if got := f.r.Status().Name; got != "handheld-000052.splog" {
		t.Fatalf("log %s, want handheld-000052.splog", got)
	}
	_ = f.r.Close()

	g := newFixture(t)
	tries := 0
	g.fs.SetCreateHook(func(name string, excl bool) error {
		if excl {
			tries++
			return &fs.PathError{Op: "open", Path: name, Err: syscall.EEXIST}
		}
		return nil
	})
	g.open()
	waitFor(t, "stopped", time.Second, func() bool { return g.r.Status().State == recorder.Stopped })
	if st := g.r.Status(); tries != 16 || !strings.Contains(st.Reason, "16 log names taken") {
		t.Fatalf("%d tries, status %+v", tries, st)
	}
	if names := g.fs.Names(dir); len(names) != 0 {
		t.Fatalf("files %v without a log", names)
	}
	g.r.RobotFrame(telemetry(1), t0) // dropped, without blocking
	if err := g.r.Close(); err != nil {
		t.Fatal(err)
	}
}

// On the real file system: O_EXCL refuses a taken name, the folder syncs,
// and a log written there reads back.
func TestOSFS(t *testing.T) {
	d := filepath.Join(t.TempDir(), "Spooder", "logs")
	var o recorder.OSFS
	if err := o.MkdirAll(d); err != nil {
		t.Fatal(err)
	}
	p := filepath.Join(d, "handheld-000001.splog")
	if err := os.WriteFile(p, []byte("keep"), 0o644); err != nil {
		t.Fatal(err)
	}
	if _, err := o.Create(p, true); !errors.Is(err, fs.ErrExist) {
		t.Fatalf("exclusive create of a taken name: %v", err)
	}
	if err := o.SyncDir(d); err != nil {
		t.Fatal(err)
	}
	if free, err := o.Free(d); err != nil || free == 0 {
		t.Fatalf("free %d, %v", free, err)
	}
	r := recorder.Open(recorder.Options{Dir: d})
	r.RobotFrame(telemetry(3), time.Now())
	if err := r.Close(); err != nil {
		t.Fatal(err)
	}
	if b, _ := os.ReadFile(p); string(b) != "keep" {
		t.Fatal("an existing log was replaced")
	}
	b, err := os.ReadFile(filepath.Join(d, "handheld-000002.splog"))
	if err != nil {
		t.Fatal(err)
	}
	rd, recs := read(t, b)
	if rd.End() != sessionlog.EndClean || len(recs) != 2 || recs[0].Kind != sessionlog.KindRobotFrame {
		t.Fatalf("end %v, records %+v", rd.End(), recs)
	}
	if c, _ := os.ReadFile(filepath.Join(d, "counter")); string(c) != "2\n" {
		t.Fatalf("counter %q", c)
	}
	if _, err := os.Stat(filepath.Join(d, "counter.tmp")); !errors.Is(err, fs.ErrNotExist) {
		t.Fatal("temporary counter left behind")
	}
}

// The log's start is taken at Open: a record stamped before it gets time
// 0, one stamped after it but before the header is written keeps its
// offset; frames are kept byte for byte.
func TestTimesFromTheStartTakenAtOpen(t *testing.T) {
	f := newFixture(t)
	gate := make(chan struct{})
	f.fs.SetCreateHook(func(string, bool) error { <-gate; return nil })
	f.open()
	if !f.r.Start().Equal(t0) {
		t.Fatalf("start %v, want %v", f.r.Start(), t0)
	}
	early, late := telemetry(1), telemetry(2)
	f.r.RobotFrame(early, t0.Add(-5*time.Millisecond))
	f.r.SentFrame(late, t0.Add(30*time.Millisecond))
	if f.r.Status().State != recorder.Opening {
		t.Fatalf("state %v before the create", f.r.Status().State)
	}
	f.clock.Advance(500 * time.Millisecond) // the header written later
	close(gate)
	f.recording()
	_ = f.r.Close()
	_, recs := read(t, f.fs.Data(f.path()))
	if len(recs) != 3 || recs[0].TimeMs != 0 || recs[1].TimeMs != 30 {
		t.Fatalf("records %+v", recs)
	}
	if !bytes.Equal(recs[0].Raw, early) || !bytes.Equal(recs[1].Raw, late) || recs[1].Kind != sessionlog.KindSentFrame {
		t.Fatal("frame bytes changed")
	}
}

// Records reach the card through the buffer: nothing but the header before
// the 2 s tick, then flushed and synced.
func TestFlushAndSyncEveryTwoSeconds(t *testing.T) {
	f := newFixture(t)
	f.open()
	f.recording()
	waitFor(t, "the ticker", time.Second, func() bool { return f.clock.Tickers() == 1 })
	header := len(f.fs.Synced(f.path()))
	for i := 0; i < 10; i++ {
		f.r.RobotFrame(telemetry(uint8(i)), t0.Add(time.Duration(i)*40*time.Millisecond))
	}
	waitFor(t, "the queue taken", time.Second, func() bool { return recorder.Queued(f.r) == 0 })
	time.Sleep(20 * time.Millisecond)
	if n := len(f.fs.Data(f.path())); n != header {
		t.Fatalf("%d bytes on the card before the tick, want the header's %d", n, header)
	}
	f.clock.Advance(recorder.SyncPeriod - time.Millisecond)
	time.Sleep(20 * time.Millisecond)
	if n := len(f.fs.Data(f.path())); n != header {
		t.Fatalf("flushed before %v", recorder.SyncPeriod)
	}
	f.clock.Advance(time.Millisecond)
	want := header + 10*(sessionlog.RecordOverhead+protocol.TelemetryFrameSize)
	waitFor(t, "the synced records", time.Second, func() bool { return len(f.fs.Synced(f.path())) == want })
	_ = f.r.Close()
}

// A full 64 KiB buffer goes to the card before the tick, in writes of at
// most 64 KiB.
func TestBufferFlushesWhenFull(t *testing.T) {
	f := newFixture(t)
	f.open()
	f.recording()
	per := sessionlog.RecordOverhead + protocol.TelemetryFrameSize
	n := recorder.BufferSize/per + 10
	for i := 0; i < n; i++ {
		f.r.RobotFrame(telemetry(uint8(i)), t0)
	}
	waitFor(t, "a buffer written", time.Second, func() bool { return len(f.fs.Writes(f.path())) >= 2 })
	for _, w := range f.fs.Writes(f.path()) {
		if w > recorder.BufferSize {
			t.Fatalf("a write of %d bytes", w)
		}
	}
	if w := f.fs.Writes(f.path()); w[1] < recorder.BufferSize-per {
		t.Fatalf("the first record write is %d bytes, want a full buffer", w[1])
	}
	_ = f.r.Close()
}

// A card that takes nothing never blocks the enqueue: the queue fills, the
// rest is dropped and counted, and the next record that finds room comes
// after a records dropped event with the count.
func TestDropsWithABlockingCard(t *testing.T) {
	f := newFixture(t)
	f.fs.SetWriteDelay(time.Hour) // until Release
	f.open()
	const n = 3000
	done := make(chan struct{})
	began := time.Now()
	go func() {
		for i := 0; i < n; i++ {
			f.r.RobotFrame(telemetry(uint8(i)), t0.Add(time.Duration(i)*time.Millisecond))
		}
		close(done)
	}()
	select {
	case <-done:
	case <-time.After(2 * time.Second):
		t.Fatal("the enqueue blocked on the card")
	}
	if d := time.Since(began); d > 500*time.Millisecond {
		t.Fatalf("%d records took %v to hand over", n, d)
	}
	f.fs.SetWriteDelay(0)
	f.fs.Release()
	waitFor(t, "the queue drained", 2*time.Second, func() bool { return recorder.Queued(f.r) == 0 })
	f.r.RobotFrame(telemetry(9), t0.Add(5*time.Second))
	if err := f.r.Close(); err != nil {
		t.Fatal(err)
	}
	rd, recs := read(t, f.fs.Data(f.path()))
	if rd.End() != sessionlog.EndClean {
		t.Fatalf("end %v", rd.End())
	}
	frames, dropped := 0, -1
	for i, r := range recs {
		switch {
		case r.Kind == sessionlog.KindRobotFrame:
			frames++
		case r.Event.Code == sessionlog.EventRecordsDropped:
			dropped = int(r.Event.Count)
			if i+1 >= len(recs) || recs[i+1].Kind != sessionlog.KindRobotFrame || recs[i+1].TimeMs != 5000 {
				t.Fatal("the records dropped event is not before the record that found room")
			}
		}
	}
	if frames != recorder.QueueSize+1 || dropped != n-recorder.QueueSize {
		t.Fatalf("%d frames written, %d dropped; want %d and %d", frames, dropped, recorder.QueueSize+1, n-recorder.QueueSize)
	}
}

// Records dropped with no later record that finds room are still counted:
// Close writes the records dropped event before the log end.
func TestDroppedCountedAtClose(t *testing.T) {
	f := newFixture(t)
	f.fs.SetWriteDelay(time.Hour) // until Release
	f.open()
	const n = recorder.QueueSize + 50
	for i := 0; i < n; i++ {
		f.r.RobotFrame(telemetry(uint8(i)), t0.Add(time.Duration(i)*time.Millisecond))
	}
	f.fs.SetWriteDelay(0)
	f.fs.Release()
	waitFor(t, "the queue drained", 2*time.Second, func() bool { return recorder.Queued(f.r) == 0 })
	if err := f.r.Close(); err != nil {
		t.Fatal(err)
	}
	rd, recs := read(t, f.fs.Data(f.path()))
	if rd.End() != sessionlog.EndClean {
		t.Fatalf("end %v", rd.End())
	}
	if len(recs) < 2 || recs[len(recs)-1].Event.Code != sessionlog.EventLogEnd {
		t.Fatal("no log end")
	}
	last := recs[len(recs)-2]
	if last.Kind != sessionlog.KindEvent || last.Event.Code != sessionlog.EventRecordsDropped || last.Event.Count != n-recorder.QueueSize {
		t.Fatalf("last record before the log end %+v; want records dropped (%d)", last, n-recorder.QueueSize)
	}
}

// Sync flushes and syncs what was queued; a card holding the sync makes it
// return after Bound, not later.
func TestSyncBounded(t *testing.T) {
	f := newFixture(t)
	f.open()
	f.recording()
	f.r.RobotFrame(telemetry(1), t0.Add(100*time.Millisecond))
	if err := f.r.Sync(); err != nil {
		t.Fatal(err)
	}
	if _, recs := read(t, f.fs.Synced(f.path())); len(recs) != 1 {
		t.Fatalf("synced records %+v, want the frame", recs)
	}
	f.fs.SetSyncDelay(2 * time.Second)
	f.r.RobotFrame(telemetry(2), t0.Add(200*time.Millisecond))
	began := time.Now()
	err := f.r.Sync()
	if d := time.Since(began); !errors.Is(err, recorder.ErrTimedOut) || d < recorder.Bound || d > 1200*time.Millisecond {
		t.Fatalf("Sync on a stalled card: %v after %v, want a timeout after 1.0 to 1.2 s", err, d)
	}
}

// Close writes the log end, and on a card whose writes block returns
// within 1.2 s; a second Close returns at once without writing, as does
// handing over records after it.
func TestCloseBoundedAndOnce(t *testing.T) {
	f := newFixture(t)
	f.open()
	f.recording()
	f.fs.SetWriteDelay(10 * time.Second)
	f.r.RobotFrame(telemetry(1), t0)
	began := time.Now()
	err := f.r.Close()
	if d := time.Since(began); !errors.Is(err, recorder.ErrTimedOut) || d > 1200*time.Millisecond || d < recorder.Bound {
		t.Fatalf("Close on a blocking card: %v after %v", err, d)
	}
	ops := len(f.fs.Ops())
	began = time.Now()
	if err := f.r.Close(); err != nil || time.Since(began) > 20*time.Millisecond {
		t.Fatalf("second Close after a timeout: %v after %v", err, time.Since(began))
	}
	for i := 0; i < 5000; i++ {
		f.r.RobotFrame(telemetry(uint8(i)), t0)
	}
	if time.Since(began) > 200*time.Millisecond {
		t.Fatal("records handed to a closed log blocked")
	}
	if len(f.fs.Ops()) != ops {
		t.Fatal("the second Close wrote")
	}

	g := newFixture(t)
	g.open()
	g.recording()
	if err := g.r.Close(); err != nil {
		t.Fatal(err)
	}
	data := g.fs.Data(g.path())
	g.r.RobotFrame(telemetry(1), t0)
	g.r.Event(sessionlog.Event{Code: sessionlog.EventNetworkLost}, t0)
	if err := g.r.Sync(); err != nil {
		t.Fatal(err)
	}
	if err := g.r.Close(); err != nil {
		t.Fatal(err)
	}
	if !bytes.Equal(g.fs.Data(g.path()), data) {
		t.Fatal("written after Close")
	}
	if rd, _ := read(t, data); rd.End() != sessionlog.EndClean {
		t.Fatalf("end %v", rd.End())
	}
}

// A failed write stops the log with its reason; records after it are
// dropped without blocking.
func TestWriteErrorStops(t *testing.T) {
	f := newFixture(t)
	f.open()
	f.recording()
	f.fs.SetWriteErr(syscall.ENOSPC)
	f.r.RobotFrame(telemetry(1), t0)
	_ = f.r.Sync()
	waitFor(t, "stopped", time.Second, func() bool { return f.r.Status().State == recorder.Stopped })
	if st := f.r.Status(); st.Reason != "card full" {
		t.Fatalf("status %+v, want stopped because the card is full", st)
	}
	began := time.Now()
	for i := 0; i < 3000; i++ {
		f.r.RobotFrame(telemetry(uint8(i)), t0)
	}
	if time.Since(began) > 200*time.Millisecond {
		t.Fatal("records after the stop blocked")
	}
	if err := f.r.Close(); err != nil {
		t.Fatal(err)
	}
}

// Below 64 MB free there is no log, and the status says why; a free space
// that cannot be read does not stop it.
func TestFreeSpaceCheck(t *testing.T) {
	f := newFixture(t)
	f.fs.SetFree(recorder.MinFree-1, nil)
	f.open()
	waitFor(t, "stopped", time.Second, func() bool { return f.r.Status().State == recorder.Stopped })
	if st := f.r.Status(); !strings.Contains(st.Reason, "64 MB") {
		t.Fatalf("status %+v", st)
	}
	if names := f.fs.Names(dir); len(names) != 0 {
		t.Fatalf("files %v", names)
	}
	g := newFixture(t)
	g.fs.SetFree(0, errors.ErrUnsupported)
	g.open()
	g.recording()
	_ = g.r.Close()
}

// A nil recorder (logging off) takes every call.
func TestNilRecorder(t *testing.T) {
	var r *recorder.Recorder
	r.RobotFrame(telemetry(1), t0)
	r.SentFrame(telemetry(1), t0)
	r.Quality(sessionlog.Quality{}, t0)
	r.Event(sessionlog.Event{Code: sessionlog.EventNetworkLost}, t0)
	if r.Sync() != nil || r.Close() != nil {
		t.Fatal("a nil recorder failed")
	}
}

// Logging is on by default; off is kept as a file beside the binary.
func TestSettingKeptBetweenRuns(t *testing.T) {
	d := t.TempDir()
	s := recorder.SettingIn(d)
	if !s.On() {
		t.Fatal("logging off without a setting")
	}
	if err := s.Save(false); err != nil {
		t.Fatal(err)
	}
	if recorder.SettingIn(d).On() {
		t.Fatal("logging on after saving off")
	}
	if _, err := os.Stat(filepath.Join(d, "logging-off")); err != nil {
		t.Fatal(err)
	}
	for range 2 {
		if err := s.Save(true); err != nil {
			t.Fatal(err)
		}
	}
	if !s.On() {
		t.Fatal("logging off after saving on")
	}
}

func TestWallClock(t *testing.T) {
	if ms, ok := recorder.WallClock(t0); !ok || ms != uint64(t0.UnixMilli()) {
		t.Errorf("a set clock: %d %v", ms, ok)
	}
	if ms, ok := recorder.WallClock(time.Unix(0, 0)); ok || ms != 0 {
		t.Errorf("an unset clock: %d %v", ms, ok)
	}
}
