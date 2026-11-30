package e2e

import (
	"bufio"
	"context"
	"io"
	"os"
	"path/filepath"
	"testing"
	"time"

	"github.com/blackfyre/spooder/desktop/handheld/internal/app"
	"github.com/blackfyre/spooder/desktop/handheld/internal/recorder"
	"github.com/blackfyre/spooder/desktop/internal/protocol"
	"github.com/blackfyre/spooder/desktop/internal/sessionlog"
)

// logRunFor is how long the logged run drives before Menu leaves it.
const logRunFor = 5500 * time.Millisecond

// A run with --log-dir writes its session log through the shipped wiring
// (ParseFlags, Start, Run, Close), and the log reads back with the desktop's
// reader: a clean end, robot frames of every type the virtual robot sends,
// command frames at 50 Hz and a quality record once a second (openspec
// change handheld-session-log, design D8).
func TestPakLogsTheRun(t *testing.T) {
	b := StartBridge(t)
	dir := filepath.Join(t.TempDir(), "logs")
	cfg, err := app.ParseFlags([]string{"--addr", b.Addr, "--log-dir", dir}, io.Discard)
	if err != nil {
		t.Fatal(err)
	}
	sys := app.OS()
	sys.PakDir = t.TempDir() // logging on, whatever is beside the test binary
	s, err := app.Start(context.Background(), cfg, sys)
	if err != nil {
		t.Fatal(err)
	}
	done := make(chan error, 1)
	go func() { done <- s.Run(context.Background()) }()
	b.WaitSessions(1, 2*time.Second)
	time.Sleep(logRunFor)
	if st := s.App.Screen(time.Now()).Log; st.State != recorder.Recording {
		t.Errorf("log state %+v while driving, want recording", st)
	}
	s.App.Press(app.ActionExit, time.Now())
	select {
	case err := <-done:
		if err != nil {
			t.Fatal(err)
		}
	case <-time.After(5 * time.Second):
		t.Fatal("the run did not end after Menu")
	}
	if err := s.Close(); err != nil {
		t.Fatal(err)
	}

	f, err := os.Open(filepath.Join(dir, recorder.LogName(1)))
	if err != nil {
		t.Fatal(err)
	}
	defer f.Close()
	rd, err := sessionlog.NewReader(bufio.NewReader(f))
	if err != nil {
		t.Fatal(err)
	}
	robot := map[protocol.FrameType]int{}
	sent := map[uint32]int{} // command frames per whole second
	var quality []uint32
	var last uint32
	for {
		rec, ok := rd.Next()
		if !ok {
			break
		}
		last = max(last, rec.TimeMs)
		switch rec.Kind {
		case sessionlog.KindRobotFrame:
			robot[rec.Frame.Type]++
		case sessionlog.KindSentFrame:
			if rec.Frame.Type == protocol.TypeCommand {
				sent[rec.TimeMs/1000]++
			}
		case sessionlog.KindQuality:
			quality = append(quality, rec.TimeMs)
		}
	}
	if rd.End() != sessionlog.EndClean {
		t.Fatalf("log %v (cut off at %d), want ended cleanly", rd.End(), rd.CutOff())
	}
	if c := rd.Counts(); c.Skipped() != 0 {
		t.Errorf("records skipped: %+v", c)
	}
	if last < uint32(5000) {
		t.Fatalf("log spans %d ms, want at least 5 s", last)
	}
	// The virtual robot sends telemetry, pose and diagnostics; calibration
	// reports only answer a calibration set, which the handheld never sends.
	for _, typ := range []protocol.FrameType{protocol.TypeTelemetry, protocol.TypePose, protocol.TypeDiagnostics} {
		if robot[typ] == 0 {
			t.Errorf("no robot frame of type %d in %v", typ, robot)
		}
	}
	whole := last / 1000 // the run's whole seconds
	for sec := uint32(1); sec < whole; sec++ {
		if n := sent[sec]; n < 45 || n > 55 {
			t.Errorf("second %d: %d command frames sent, want 45 to 55", sec, n)
		}
	}
	if n := uint32(len(quality)); n+1 < whole || n > whole+1 {
		t.Errorf("%d quality records over %d whole seconds", n, whole)
	}
	for i := 1; i < len(quality); i++ {
		if gap := quality[i] - quality[i-1]; gap < 500 || gap > 1500 {
			t.Errorf("quality records %d and %d are %d ms apart", i-1, i, gap)
		}
	}
}
