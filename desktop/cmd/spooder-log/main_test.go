package main

import (
	"bufio"
	"bytes"
	"encoding/hex"
	"fmt"
	"os"
	"path/filepath"
	"strconv"
	"strings"
	"testing"

	"github.com/blackfyre/spooder/desktop/internal/protocol"
	"github.com/blackfyre/spooder/desktop/internal/sessionlog"
)

// logBuilder writes a log in memory.
type logBuilder struct {
	buf bytes.Buffer
	w   *sessionlog.Writer
}

func newLog(t *testing.T, version uint8) *logBuilder {
	t.Helper()
	b := &logBuilder{}
	w, err := sessionlog.NewWriter(&b.buf, sessionlog.Header{
		Writer: sessionlog.WriterHandheld, ProtocolVersion: version, Counter: 7,
		WallClockKnown: true, WallClockMs: 1796000000000, Identity: "test",
	})
	if err != nil {
		t.Fatal(err)
	}
	b.w = w
	return b
}

func telemetry(seq uint8, mv uint16) []byte {
	return protocol.EncodeTelemetry(protocol.Telemetry{VoltageMv: mv, CurrentMa: 1500}, seq)
}

func command(seq uint8) []byte {
	return protocol.EncodeCommand(protocol.Command{Speed: 50}, seq)
}

func must(t *testing.T, errs ...error) {
	t.Helper()
	for _, err := range errs {
		if err != nil {
			t.Fatal(err)
		}
	}
}

func writeFile(t *testing.T, path string, data []byte) {
	t.Helper()
	must(t, os.WriteFile(path, data, 0o644))
}

func readFile(t *testing.T, path string) string {
	t.Helper()
	b, err := os.ReadFile(path)
	if err != nil {
		t.Fatal(err)
	}
	return string(b)
}

func runTool(args ...string) (code int, stdout, stderr string) {
	var o, e bytes.Buffer
	code = run(args, &o, &e)
	return code, o.String(), e.String()
}

func csvFiles(t *testing.T, dir string) []string {
	t.Helper()
	m, err := filepath.Glob(filepath.Join(dir, "*.csv"))
	if err != nil {
		t.Fatal(err)
	}
	for i := range m {
		m[i] = filepath.Base(m[i])
	}
	return m
}

// goodLog is the telemetry scenario's log: three telemetry records at 40,
// 80 and 120 ms, a command, a quality record and events, ending cleanly.
func goodLog(t *testing.T) []byte {
	t.Helper()
	l := newLog(t, protocol.Version)
	must(t,
		l.w.RobotFrame(40, telemetry(1, 7400)),
		l.w.SentFrame(41, command(9)),
		l.w.RobotFrame(80, telemetry(2, 7350)),
		l.w.RobotFrame(120, telemetry(3, 7300)),
		l.w.Quality(1000, sessionlog.Quality{Sent: 50, Lost: 2, Telemetry: 25, SignalDbm: -52, SignalKnown: true}),
		l.w.Quality(2000, sessionlog.Quality{Sent: 99, OffNetwork: true}),
		l.w.Event(2001, sessionlog.Event{Code: sessionlog.EventLeaveEnded, Action: sessionlog.LeaveSuspend, Outcome: sessionlog.LeaveConfirmed}),
		l.w.Event(2002, sessionlog.Event{Code: sessionlog.EventResumed}),
		l.w.Event(2003, sessionlog.Event{Code: sessionlog.EventGestureAccepted, Gesture: 2}),
		l.w.Event(2004, sessionlog.Event{Code: sessionlog.EventLogEnd}),
	)
	return l.buf.Bytes()
}

// column returns the CSV's column named name, without the header.
func column(t *testing.T, text, name string) []string {
	t.Helper()
	lines := strings.Split(strings.TrimSuffix(text, "\n"), "\n")
	idx := -1
	for i, h := range strings.Split(lines[0], ",") {
		if h == name {
			idx = i
		}
	}
	if idx < 0 {
		t.Fatalf("no column %s in %q", name, lines[0])
	}
	var out []string
	for _, l := range lines[1:] {
		out = append(out, strings.Split(l, ",")[idx])
	}
	return out
}

func TestTelemetryToCSV(t *testing.T) {
	dir := t.TempDir()
	log := filepath.Join(dir, "handheld-000007.splog")
	writeFile(t, log, goodLog(t))
	code, out, errOut := runTool(log)
	if code != 0 {
		t.Fatalf("exit %d, stderr %q", code, errOut)
	}
	if got, want := strings.Join(csvFiles(t, dir), " "),
		"handheld-000007-commands.csv handheld-000007-events.csv handheld-000007-quality.csv handheld-000007-telemetry.csv"; got != want {
		t.Fatalf("files %q, want %q (only those with rows)", got, want)
	}
	tel := readFile(t, filepath.Join(dir, "handheld-000007-telemetry.csv"))
	lines := strings.Split(strings.TrimSuffix(tel, "\n"), "\n")
	if len(lines) != 4 {
		t.Fatalf("telemetry CSV has %d lines, want a header and three rows:\n%s", len(lines), tel)
	}
	// The header is the golden file's field names without version and type.
	names, _ := frameColumns(protocol.Frame{Type: protocol.TypeTelemetry})
	if want := "time_s," + strings.Join(names, ","); lines[0] != want {
		t.Errorf("header %q, want %q", lines[0], want)
	}
	if !strings.HasPrefix(lines[0], "time_s,seq,bodyMode,") {
		t.Errorf("header %q does not start with time_s,seq,bodyMode", lines[0])
	}
	if got := strings.Join(column(t, tel, "time_s"), " "); got != "0.040 0.080 0.120" {
		t.Errorf("times %q", got)
	}
	if got := strings.Join(column(t, tel, "voltageMv"), " "); got != "7400 7350 7300" {
		t.Errorf("voltageMv %q", got)
	}
	if got := strings.Join(column(t, tel, "seq"), " "); got != "1 2 3" {
		t.Errorf("seq %q", got)
	}

	if got, want := readFile(t, filepath.Join(dir, "handheld-000007-quality.csv")),
		"time_s,sent,sendErrors,invalid,lost,late,dropped,telemetry,pose,diagnostics,calibrationReport,signalDbm,offNetwork\n"+
			"1.000,50,0,0,2,0,0,25,0,0,0,-52,0\n"+
			"2.000,99,0,0,0,0,0,0,0,0,0,,1\n"; got != want {
		t.Errorf("quality CSV\n%s\nwant\n%s", got, want)
	}
	if got, want := readFile(t, filepath.Join(dir, "handheld-000007-events.csv")),
		"time_s,event,action,outcome,wallClockMs,gesture,count,waitedMs,mode,uptimeMs\n"+
			"2.001,leave_ended,suspend,confirmed,,,,,,\n"+
			"2.002,resumed,,,,,,,,\n"+
			"2.003,gesture_accepted,,,,2,,,,\n"+
			"2.004,log_end,,,,,,,,\n"; got != want {
		t.Errorf("events CSV\n%s\nwant\n%s", got, want)
	}
	if got := strings.Join(column(t, readFile(t, filepath.Join(dir, "handheld-000007-commands.csv")), "speed"), " "); got != "50" {
		t.Errorf("commands speed %q", got)
	}
	for _, want := range []string{"handheld", "session:    7", "2026-11-30 ", "duration:   2.004 s",
		"3 robot frames, 1 sent frames, 2 quality, 4 events", "skipped:    0", "ended cleanly"} {
		if !strings.Contains(out, want) {
			t.Errorf("summary lacks %q:\n%s", want, out)
		}
	}
	if left, _ := filepath.Glob(filepath.Join(dir, ".spooder-log-*")); len(left) != 0 {
		t.Errorf("temporary files left: %v", left)
	}
}

func TestOutputDirectory(t *testing.T) {
	dir, out := t.TempDir(), t.TempDir()
	log := filepath.Join(dir, "a.splog")
	writeFile(t, log, goodLog(t))
	if code, _, e := runTool("-o", out, log); code != 0 {
		t.Fatalf("exit %d: %s", code, e)
	}
	if n := len(csvFiles(t, dir)); n != 0 {
		t.Errorf("%d CSV files beside the log with -o", n)
	}
	if n := len(csvFiles(t, out)); n != 4 {
		t.Errorf("%d CSV files in -o, want 4", n)
	}
	// The mode a file the user writes gets (0666 less the umask).
	plain, err := os.Create(filepath.Join(t.TempDir(), "plain"))
	if err != nil {
		t.Fatal(err)
	}
	pfi, err := plain.Stat()
	plain.Close()
	if err != nil {
		t.Fatal(err)
	}
	for _, name := range csvFiles(t, out) {
		fi, err := os.Stat(filepath.Join(out, name))
		if err != nil {
			t.Fatal(err)
		}
		if fi.Mode().Perm() != pfi.Mode().Perm() {
			t.Errorf("%s: mode %v, want %v as any file the user writes", name, fi.Mode().Perm(), pfi.Mode().Perm())
		}
	}
}

func TestNoOverwriteWithoutForce(t *testing.T) {
	dir := t.TempDir()
	log := filepath.Join(dir, "a.splog")
	writeFile(t, log, goodLog(t))
	if code, _, e := runTool(log); code != 0 {
		t.Fatalf("first run: exit %d: %s", code, e)
	}
	tel := filepath.Join(dir, "a-telemetry.csv")
	events := filepath.Join(dir, "a-events.csv")
	writeFile(t, tel, []byte("edited\n"))
	must(t, os.Remove(events))
	code, out, errOut := runTool(log)
	if code == 0 {
		t.Error("second run without -f exits 0")
	}
	if !strings.Contains(errOut, "a-") || !strings.Contains(errOut, "exists") {
		t.Errorf("stderr %q does not name the existing file", errOut)
	}
	if out != "" {
		t.Errorf("summary printed for a log not written: %q", out)
	}
	if got := readFile(t, tel); got != "edited\n" {
		t.Errorf("telemetry overwritten without -f: %q", got)
	}
	if _, err := os.Stat(events); err == nil {
		t.Error("the second run wrote the missing events file: it must write nothing for that log")
	}
	if code, _, e := runTool("-f", log); code != 0 {
		t.Fatalf("-f run: exit %d: %s", code, e)
	}
	if got := readFile(t, tel); !strings.HasPrefix(got, "time_s,") {
		t.Errorf("-f did not overwrite: %q", got)
	}
	if _, err := os.Stat(events); err != nil {
		t.Errorf("-f did not write the events: %v", err)
	}
}

func TestCutOffLog(t *testing.T) {
	l := newLog(t, protocol.Version)
	must(t,
		l.w.RobotFrame(40, telemetry(1, 7400)),
		l.w.SentFrame(500, command(1)),
		// Time steps back: the duration is the largest time, not the last.
		l.w.RobotFrame(80, telemetry(2, 7350)),
	)
	cut := l.buf.Len()
	must(t, l.w.RobotFrame(120, telemetry(3, 7300)))
	data := l.buf.Bytes()[:cut+5]

	dir := t.TempDir()
	log := filepath.Join(dir, "cut.splog")
	writeFile(t, log, data)
	code, out, errOut := runTool(log)
	if code != 0 {
		t.Fatalf("exit %d for a cut-off log: %s", code, errOut)
	}
	tel := readFile(t, filepath.Join(dir, "cut-telemetry.csv"))
	if got := strings.Join(column(t, tel, "time_s"), " "); got != "0.040 0.080" {
		t.Errorf("times %q, want the records before the cut", got)
	}
	for _, want := range []string{"cut off at byte " + strconv.Itoa(cut), "duration:   0.500 s", "2 robot frames, 1 sent frames"} {
		if !strings.Contains(out, want) {
			t.Errorf("summary lacks %q:\n%s", want, out)
		}
	}
}

func TestRefusedAmongGood(t *testing.T) {
	dir := t.TempDir()
	bad := filepath.Join(dir, "bad.splog")
	writeFile(t, bad, []byte("not a session log at all, just text"))
	older := filepath.Join(dir, "older.splog")
	ol := newLog(t, protocol.Version-1)
	must(t, ol.w.RobotFrame(40, telemetry(1, 7400)), ol.w.Event(41, sessionlog.Event{Code: sessionlog.EventLogEnd}))
	writeFile(t, older, ol.buf.Bytes())
	good := filepath.Join(dir, "good.splog")
	writeFile(t, good, goodLog(t))

	// The refused logs come first: the good one is converted after them.
	code, out, errOut := runTool(bad, older, good)
	if code == 0 {
		t.Error("exit 0 with refused logs")
	}
	if got := strings.Join(csvFiles(t, dir), " "); got != "good-commands.csv good-events.csv good-quality.csv good-telemetry.csv" {
		t.Errorf("files %q: only the good log's", got)
	}
	lines := strings.Split(strings.TrimSuffix(errOut, "\n"), "\n")
	if len(lines) != 2 {
		t.Fatalf("stderr %q, want one error per refused log", errOut)
	}
	if !strings.Contains(lines[0], bad) || !strings.Contains(lines[0], "header") {
		t.Errorf("bad header error %q names neither the file nor the reason", lines[0])
	}
	versions := fmt.Sprintf("version %d, this reader reads version %d", protocol.Version-1, protocol.Version)
	if !strings.Contains(lines[1], older) || !strings.Contains(lines[1], versions) {
		t.Errorf("other version error %q, want the file and %q", lines[1], versions)
	}
	if !strings.Contains(out, good) || strings.Contains(out, bad) || strings.Contains(out, older) {
		t.Errorf("summary %q: want only the good log's", out)
	}
}

func TestUsage(t *testing.T) {
	if code, _, _ := runTool(); code != exitUsage {
		t.Errorf("no logs: exit %d, want %d", code, exitUsage)
	}
	if code, _, _ := runTool("-x", "a.splog"); code != exitUsage {
		t.Errorf("unknown flag: exit %d, want %d", code, exitUsage)
	}
	if code, _, _ := runTool("-h"); code != exitOK {
		t.Errorf("-h: exit %d, want %d", code, exitOK)
	}
	if code, _, e := runTool(filepath.Join(t.TempDir(), "missing.splog")); code != exitFailed || !strings.Contains(e, "missing.splog") {
		t.Errorf("missing file: exit %d, stderr %q", code, e)
	}
}

// fixtureLog is the handheld fixture's log: every item's bytes in order.
func fixtureLog(t *testing.T) []byte {
	t.Helper()
	return namedFixtureLog(t, "session_log_handheld.txt")
}

// namedFixtureLog is a session log fixture's log: every item's bytes in
// order.
func namedFixtureLog(t *testing.T, name string) []byte {
	t.Helper()
	dir := os.Getenv("SPOODER_SESSION_LOG_GOLDEN_DIR")
	if dir == "" {
		dir = filepath.Join("..", "..", "..", "test", "golden")
	}
	f, err := os.Open(filepath.Join(dir, name))
	if err != nil {
		t.Fatal(err)
	}
	defer f.Close()
	var out []byte
	sc := bufio.NewScanner(f)
	sc.Buffer(make([]byte, 64*1024), 1024*1024)
	for sc.Scan() {
		p := strings.Split(sc.Text(), " ")
		var h string
		switch p[0] {
		case "header":
			h = p[1]
			if len(p) > 2 && !strings.Contains(p[2], "=") {
				h = p[2] // a named header, as in the bridge fixture
			}
		case "record":
			h = p[2]
		default:
			continue
		}
		b, err := hex.DecodeString(h)
		if err != nil {
			t.Fatal(err)
		}
		out = append(out, b...)
	}
	must(t, sc.Err())
	return out
}

func TestHandheldFixture(t *testing.T) {
	dir := t.TempDir()
	log := filepath.Join(dir, "fixture.splog")
	writeFile(t, log, fixtureLog(t))
	code, out, errOut := runTool(log)
	if code != 0 {
		t.Fatalf("exit %d: %s", code, errOut)
	}
	if got, want := strings.Join(csvFiles(t, dir), " "),
		"fixture-calibration-report.csv fixture-calibration-set.csv fixture-commands.csv fixture-diagnostics.csv "+
			"fixture-events.csv fixture-pose.csv fixture-quality.csv fixture-telemetry.csv"; got != want {
		t.Errorf("files %q, want %q", got, want)
	}
	for _, want := range []string{"session:    42", "duration:   6.590 s", "skipped:    1 (unknown kind 1,", "ended cleanly"} {
		if !strings.Contains(out, want) {
			t.Errorf("summary lacks %q:\n%s", want, out)
		}
	}
	if got := strings.Join(column(t, readFile(t, filepath.Join(dir, "fixture-events.csv")), "waitedMs"), ""); got != "1003" {
		t.Errorf("waitedMs column %q", got)
	}
}

// The bridge fixture converts: its log started event is the events CSV's
// first row at 0.000 with WiFi drive and 12500 ms (spec: Bridge log start),
// its calibration set goes to the calibration set CSV with its decoded
// fields (spec: Calibration set recorded) and its link counts to a CSV of
// their own.
func TestBridgeFixture(t *testing.T) {
	dir := t.TempDir()
	log := filepath.Join(dir, "bridge-000013.splog")
	writeFile(t, log, namedFixtureLog(t, "session_log_bridge.txt"))
	code, out, errOut := runTool(log)
	if code != 0 {
		t.Fatalf("exit %d: %s", code, errOut)
	}
	p := "bridge-000013-"
	if got, want := strings.Join(csvFiles(t, dir), " "),
		p+"bridge-link-counts.csv "+p+"calibration-set.csv "+p+"commands.csv "+p+"diagnostics.csv "+
			p+"events.csv "+p+"pose.csv "+p+"telemetry.csv"; got != want {
		t.Errorf("files %q, want %q", got, want)
	}
	events := strings.Split(readFile(t, filepath.Join(dir, p+"events.csv")), "\n")
	if events[1] != "0.000,bridge_log_started,,,,,,,wifi_drive,12500" {
		t.Errorf("events first row %q", events[1])
	}
	if got, want := readFile(t, filepath.Join(dir, p+"bridge-link-counts.csv")), "time_s,accepted,rejected\n1.000,1042,3\n"; got != want {
		t.Errorf("bridge link counts CSV\n%s\nwant\n%s", got, want)
	}
	// calibration_set_default_joint0 of protocol_v5.txt, decoded.
	if got, want := readFile(t, filepath.Join(dir, p+"calibration-set.csv")),
		"time_s,seq,requestId,joint,offsetCentideg,pulse0Us,pulse180Us,flags\n0.060,1,1,0,9000,500,2500,0\n"; got != want {
		t.Errorf("calibration set CSV\n%s\nwant\n%s", got, want)
	}
	for _, want := range []string{"writer:     bridge", "session:    13", "started:    not known", "duration:   1.020 s",
		"3 robot frames, 2 sent frames, 0 quality, 3 events, 1 bridge link counts", "skipped:    0", "ended cleanly"} {
		if !strings.Contains(out, want) {
			t.Errorf("summary lacks %q:\n%s", want, out)
		}
	}
}

// bridgeLog writes a bridge log in memory.
func bridgeLog(t *testing.T) *logBuilder {
	t.Helper()
	b := &logBuilder{}
	w, err := sessionlog.NewWriter(&b.buf, sessionlog.Header{
		Writer: sessionlog.WriterBridge, ProtocolVersion: protocol.Version, Counter: 13, Identity: "test",
	})
	if err != nil {
		t.Fatal(err)
	}
	b.w = w
	return b
}

func linkCounts(accepted, rejected uint32) []byte {
	return sessionlog.EncodeBridgeLinkCounts(sessionlog.BridgeLinkCounts{Accepted: accepted, Rejected: rejected})
}

// Two bridge link counts records give a header row and two rows, each with
// the record's time and both counts (spec: Bridge link counts converted).
func TestBridgeLinkCountsConverted(t *testing.T) {
	l := bridgeLog(t)
	must(t,
		l.w.Event(0, sessionlog.Event{Code: sessionlog.EventBridgeLogStarted, Mode: sessionlog.BootSetup, UptimeMs: 4000}),
		l.w.Record(sessionlog.KindBridgeLinkCounts, 20, linkCounts(1, 0)),
		l.w.Record(sessionlog.KindBridgeLinkCounts, 1020, linkCounts(51, 2)),
		l.w.Event(1500, sessionlog.Event{Code: sessionlog.EventLogEnd}),
	)
	dir := t.TempDir()
	log := filepath.Join(dir, "b.splog")
	writeFile(t, log, l.buf.Bytes())
	if code, _, e := runTool(log); code != 0 {
		t.Fatalf("exit %d: %s", code, e)
	}
	if got, want := readFile(t, filepath.Join(dir, "b-bridge-link-counts.csv")),
		"time_s,accepted,rejected\n0.020,1,0\n1.020,51,2\n"; got != want {
		t.Errorf("bridge link counts CSV\n%s\nwant\n%s", got, want)
	}
	if got := strings.Join(column(t, readFile(t, filepath.Join(dir, "b-events.csv")), "mode"), " "); got != "setup " {
		t.Errorf("mode column %q, want setup then empty", got)
	}
}

// A 7-byte bridge link counts payload and a bridge log started event cut
// before its time since power-up are skipped and counted, and neither gives
// a row (spec: Short bridge payloads).
func TestShortBridgePayloadsConverted(t *testing.T) {
	l := bridgeLog(t)
	must(t,
		l.w.Record(sessionlog.KindBridgeLinkCounts, 20, linkCounts(1, 0)[:7]),
		l.w.Record(sessionlog.KindEvent, 21, []byte{byte(sessionlog.EventBridgeLogStarted), byte(sessionlog.BootWiFiDrive), 0xD4}),
		l.w.RobotFrame(40, telemetry(1, 7400)),
		l.w.Event(41, sessionlog.Event{Code: sessionlog.EventLogEnd}),
	)
	dir := t.TempDir()
	log := filepath.Join(dir, "s.splog")
	writeFile(t, log, l.buf.Bytes())
	code, out, e := runTool(log)
	if code != 0 {
		t.Fatalf("exit %d: %s", code, e)
	}
	if got := strings.Join(csvFiles(t, dir), " "); got != "s-events.csv s-telemetry.csv" {
		t.Errorf("files %q: no bridge link counts file", got)
	}
	if got := readFile(t, filepath.Join(dir, "s-events.csv")); strings.Contains(got, "bridge_log_started") {
		t.Errorf("events CSV holds the short bridge log started event:\n%s", got)
	}
	if !strings.Contains(out, "skipped:    2 (unknown kind 0, unknown event 0, short payload 2,") {
		t.Errorf("summary does not count both as skipped short payloads:\n%s", out)
	}
}
