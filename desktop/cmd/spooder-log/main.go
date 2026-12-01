// Command spooder-log converts session logs (openspec session-log) to CSV:
// for each log, one file per content beside it (or in -o), only those with
// rows, and a summary on stdout; see --help.
package main

import (
	"bufio"
	"bytes"
	"encoding/csv"
	"errors"
	"flag"
	"fmt"
	"io"
	"io/fs"
	"math/rand/v2"
	"os"
	"path/filepath"
	"strconv"
	"strings"
	"time"

	"github.com/blackfyre/spooder/desktop/internal/protocol"
	"github.com/blackfyre/spooder/desktop/internal/sessionlog"
)

func main() {
	os.Exit(run(os.Args[1:], os.Stdout, os.Stderr))
}

// Exit codes.
const (
	exitOK     = 0
	exitFailed = 1 // a log was refused, failed to read or could not be written
	exitUsage  = 2
)

// run converts every log named in args and returns the exit code: the logs
// it can convert are converted even when others fail.
func run(args []string, stdout, stderr io.Writer) int {
	fl := flag.NewFlagSet("spooder-log", flag.ContinueOnError)
	fl.SetOutput(stderr)
	outDir := fl.String("o", "", "write the CSV files to this `directory` instead of beside each log")
	force := fl.Bool("f", false, "overwrite existing CSV files")
	fl.Usage = func() {
		fmt.Fprintln(stderr, "usage: spooder-log [-o dir] [-f] log.splog...")
		fmt.Fprintln(stderr, "Converts Spooder session logs to CSV files named <log>-<content>.csv, and prints a summary of each.")
		fl.PrintDefaults()
	}
	if err := fl.Parse(args); err != nil {
		if errors.Is(err, flag.ErrHelp) {
			return exitOK
		}
		return exitUsage
	}
	if fl.NArg() == 0 {
		fl.Usage()
		return exitUsage
	}
	code := exitOK
	for _, path := range fl.Args() {
		if err := convert(path, *outDir, *force, stdout); err != nil {
			fmt.Fprintf(stderr, "spooder-log: %s: %v\n", path, err)
			code = exitFailed
		}
	}
	return code
}

// table is one CSV file's content: its suffix, header and rows.
type table struct {
	suffix string
	header []string
	rows   [][]string
}

// conversion is one log read into its tables.
type conversion struct {
	header  sessionlog.Header
	counts  sessionlog.Counts
	end     sessionlog.End
	cutOff  int64
	maxTime uint32
	tables  map[string]*table
	order   []string // table suffixes in first-row order
}

func (c *conversion) add(suffix string, header, row []string) {
	t := c.tables[suffix]
	if t == nil {
		t = &table{suffix: suffix, header: header}
		c.tables[suffix] = t
		c.order = append(c.order, suffix)
	}
	t.rows = append(t.rows, row)
}

// convert reads one log whole, then writes its CSV files and prints its
// summary. A log the reader refuses, or whose input fails, gets no file.
func convert(path, outDir string, force bool, stdout io.Writer) error {
	f, err := os.Open(path)
	if err != nil {
		return err
	}
	defer f.Close()
	c, err := read(bufio.NewReader(f))
	if err != nil {
		return err
	}
	dir := outDir
	if dir == "" {
		dir = filepath.Dir(path)
	}
	base := strings.TrimSuffix(filepath.Base(path), filepath.Ext(path))
	targets := make([]string, len(c.order))
	for i, s := range c.order {
		targets[i] = filepath.Join(dir, base+"-"+s+".csv")
	}
	if !force {
		for _, t := range targets {
			if _, err := os.Lstat(t); err == nil {
				return fmt.Errorf("%s exists (-f overwrites); nothing written for this log", t)
			} else if !errors.Is(err, fs.ErrNotExist) {
				return err
			}
		}
	}
	for i, s := range c.order {
		if err := writeWhole(targets[i], c.tables[s]); err != nil {
			return err
		}
	}
	summarise(stdout, path, c, targets)
	return nil
}

// read reads a log into its tables.
func read(r io.Reader) (*conversion, error) {
	rd, err := sessionlog.NewReader(r)
	if err != nil {
		return nil, err
	}
	c := &conversion{header: rd.Header(), tables: map[string]*table{}}
	for {
		rec, ok := rd.Next()
		if !ok {
			break
		}
		c.maxTime = max(c.maxTime, rec.TimeMs)
		t := seconds(rec.TimeMs)
		switch rec.Kind {
		case sessionlog.KindRobotFrame, sessionlog.KindSentFrame:
			names, values := frameColumns(rec.Frame)
			c.add(frameSuffix(rec.Kind, rec.Frame.Type), append([]string{"time_s"}, names...), append([]string{t}, values...))
		case sessionlog.KindQuality:
			c.add("quality", qualityHeader, append([]string{t}, qualityRow(rec.Quality)...))
		case sessionlog.KindBridgeLinkCounts:
			n := rec.BridgeLinkCounts
			c.add("bridge-link-counts", bridgeLinkCountsHeader, []string{t,
				strconv.FormatUint(uint64(n.Accepted), 10), strconv.FormatUint(uint64(n.Rejected), 10)})
		case sessionlog.KindEvent:
			c.add("events", eventHeader, append([]string{t}, eventRow(rec.Event)...))
		}
	}
	c.counts, c.end, c.cutOff = rd.Counts(), rd.End(), rd.CutOff()
	if c.end == sessionlog.EndFailed {
		return nil, fmt.Errorf("reading failed: %w", rd.Err())
	}
	return c, nil
}

// seconds is a record time in seconds with three decimals.
func seconds(ms uint32) string {
	return fmt.Sprintf("%d.%03d", ms/1000, ms%1000)
}

// frameColumns are a frame's columns as the link protocol's golden file
// names and values them (protocol.Fields), without version and type, which
// are constant within a file.
func frameColumns(f protocol.Frame) (names, values []string) {
	for _, nv := range protocol.Fields(f) {
		n, v, _ := strings.Cut(nv, "=")
		if n == "version" || n == "type" {
			continue
		}
		names = append(names, n)
		values = append(values, v)
	}
	return names, values
}

// frameSuffix is the file suffix of a frame record: robot frames by type,
// sent frames as commands and calibration set (any other sent type, which
// no writer sends, gets a sent- suffix of its own).
func frameSuffix(k sessionlog.Kind, t protocol.FrameType) string {
	name := strings.ReplaceAll(t.Name(), "_", "-")
	if k == sessionlog.KindRobotFrame {
		return name
	}
	switch t {
	case protocol.TypeCommand:
		return "commands"
	case protocol.TypeCalibrationSet:
		return name
	}
	return "sent-" + name
}

var qualityHeader = []string{"time_s", "sent", "sendErrors", "invalid", "lost", "late", "dropped",
	"telemetry", "pose", "diagnostics", "calibrationReport", "signalDbm", "offNetwork"}

// qualityRow is a quality record's columns; signalDbm is empty when the
// signal level is not known.
func qualityRow(q sessionlog.Quality) []string {
	u := func(v uint32) string { return strconv.FormatUint(uint64(v), 10) }
	signal := ""
	if q.SignalKnown {
		signal = strconv.Itoa(int(q.SignalDbm))
	}
	off := "0"
	if q.OffNetwork {
		off = "1"
	}
	return []string{u(q.Sent), u(q.SendErrors), u(q.Invalid), u(q.Lost), u(q.Late), u(q.Dropped),
		u(uint32(q.Telemetry)), u(uint32(q.Pose)), u(uint32(q.Diagnostics)), u(uint32(q.CalibrationReport)),
		signal, off}
}

var bridgeLinkCountsHeader = []string{"time_s", "accepted", "rejected"}

var eventHeader = []string{"time_s", "event", "action", "outcome", "wallClockMs", "gesture", "count", "waitedMs", "mode", "uptimeMs"}

// eventRow is an event record's columns, named as the session log fixtures
// name them; only the detail of the event's code is filled in, and a resumed
// event's wallClockMs is empty when the wall clock was not known (0).
func eventRow(e sessionlog.Event) []string {
	row := []string{e.Code.String(), "", "", "", "", "", "", "", ""}
	switch e.Code {
	case sessionlog.EventLeaveStarted:
		row[1] = e.Action.String()
	case sessionlog.EventLeaveEnded:
		row[1], row[2] = e.Action.String(), e.Outcome.String()
	case sessionlog.EventResumed:
		if e.WallClockMs != 0 {
			row[3] = strconv.FormatUint(e.WallClockMs, 10)
		}
	case sessionlog.EventGestureAccepted, sessionlog.EventGestureRefused:
		row[4] = strconv.Itoa(int(e.Gesture))
	case sessionlog.EventRecordsDropped:
		row[5] = strconv.FormatUint(uint64(e.Count), 10)
	case sessionlog.EventSyncTimedOut:
		row[6] = strconv.Itoa(int(e.WaitedMs))
	case sessionlog.EventBridgeLogStarted:
		row[7], row[8] = e.Mode.String(), strconv.FormatUint(uint64(e.UptimeMs), 10)
	}
	return row
}

// createTemp creates a new temporary file in dir with mode 0666 less the
// umask, as any file the user writes (os.CreateTemp makes it 0600).
func createTemp(dir string) (*os.File, error) {
	for {
		name := filepath.Join(dir, ".spooder-log-"+strconv.FormatUint(rand.Uint64(), 36)+".csv")
		f, err := os.OpenFile(name, os.O_WRONLY|os.O_CREATE|os.O_EXCL, 0o666)
		if !errors.Is(err, fs.ErrExist) {
			return f, err
		}
	}
}

// writeWhole writes a table to path whole: to a temporary file in its
// directory, synced, then renamed over path.
func writeWhole(path string, t *table) error {
	var b bytes.Buffer
	w := csv.NewWriter(&b)
	if err := w.Write(t.header); err != nil {
		return err
	}
	if err := w.WriteAll(t.rows); err != nil {
		return err
	}
	f, err := createTemp(filepath.Dir(path))
	if err != nil {
		return err
	}
	tmp := f.Name()
	ok := false
	defer func() {
		if !ok {
			f.Close()
			os.Remove(tmp)
		}
	}()
	if _, err := f.Write(b.Bytes()); err != nil {
		return err
	}
	if err := f.Sync(); err != nil {
		return err
	}
	if err := f.Close(); err != nil {
		return err
	}
	if err := os.Rename(tmp, path); err != nil {
		return err
	}
	ok = true
	return nil
}

// summarise prints a converted log's summary.
func summarise(w io.Writer, path string, c *conversion, files []string) {
	h := c.header
	fmt.Fprintf(w, "%s\n", path)
	fmt.Fprintf(w, "  writer:     %s, build %q, link protocol %d\n", h.Writer, h.Identity, h.ProtocolVersion)
	fmt.Fprintf(w, "  session:    %d\n", h.Counter)
	if h.WallClockKnown {
		fmt.Fprintf(w, "  started:    %s\n", time.UnixMilli(int64(h.WallClockMs)).UTC().Format("2006-01-02 15:04:05.000 UTC"))
	} else {
		fmt.Fprintf(w, "  started:    not known\n")
	}
	fmt.Fprintf(w, "  duration:   %s s\n", seconds(c.maxTime))
	n := c.counts
	fmt.Fprintf(w, "  records:    %d robot frames, %d sent frames, %d quality, %d events, %d bridge link counts\n",
		n.RobotFrames, n.SentFrames, n.Qualities, n.Events, n.BridgeLinkCounts)
	fmt.Fprintf(w, "  skipped:    %d (unknown kind %d, unknown event %d, short payload %d, invalid frame %d)\n",
		n.Skipped(), n.UnknownKinds, n.UnknownEvents, n.ShortPayloads, n.InvalidFrames)
	switch c.end {
	case sessionlog.EndClean:
		fmt.Fprintf(w, "  end:        ended cleanly\n")
	case sessionlog.EndCutOff:
		fmt.Fprintf(w, "  end:        cut off at byte %d\n", c.cutOff)
	default:
		fmt.Fprintf(w, "  end:        %s\n", c.end)
	}
	for _, f := range files {
		fmt.Fprintf(w, "  wrote:      %s\n", f)
	}
}
