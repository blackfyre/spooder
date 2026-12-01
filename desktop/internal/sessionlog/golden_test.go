package sessionlog

import (
	"bufio"
	"bytes"
	"encoding/hex"
	"errors"
	"fmt"
	"os"
	"path/filepath"
	"strconv"
	"strings"
	"testing"

	"github.com/blackfyre/spooder/desktop/internal/protocol"
)

// The fixtures, test/golden/session_log_common.txt,
// session_log_handheld.txt and session_log_bridge.txt, are written by hand
// (test/CLAUDE.md). SPOODER_SESSION_LOG_GOLDEN_DIR names a directory with
// other copies of them, as the other fixtures' variables do.
const (
	commonFixture   = "session_log_common.txt"
	handheldFixture = "session_log_handheld.txt"
	bridgeFixture   = "session_log_bridge.txt"
)

func goldenDir() string {
	if d := os.Getenv("SPOODER_SESSION_LOG_GOLDEN_DIR"); d != "" {
		return d
	}
	return filepath.Join("..", "..", "..", "test", "golden")
}

// protocolGolden is the link protocol's golden file, whose vectors the
// handheld fixture's frames are.
var protocolGolden = filepath.Join("..", "..", "..", "test", "golden", "protocol_v5.txt")

// item is one fixture line.
type item struct {
	line   int
	tag    string // header, record, rejected
	name   string
	data   []byte
	order  []string // field names in line order
	fields map[string]string
}

func (it item) get(name string) string { return it.fields[name] }

func (it item) num(name string) uint64 {
	v, err := strconv.ParseUint(it.fields[name], 10, 64)
	if err != nil {
		panic(fmt.Sprintf("line %d: field %s=%q: %v", it.line, name, it.fields[name], err))
	}
	return v
}

func (it item) has(name string) bool { _, ok := it.fields[name]; return ok }

// readItems parses a fixture. In the handheld fixture the header line has
// no name.
func readItems(path string) ([]item, error) {
	f, err := os.Open(path)
	if err != nil {
		return nil, err
	}
	defer f.Close()
	var out []item
	sc := bufio.NewScanner(f)
	sc.Buffer(make([]byte, 64*1024), 1024*1024)
	for line := 1; sc.Scan(); line++ {
		text := sc.Text()
		if text == "" || strings.HasPrefix(text, "#") {
			continue
		}
		parts := strings.Split(text, " ")
		it := item{line: line, tag: parts[0], fields: map[string]string{}}
		rest := parts[1:]
		if !(it.tag == "header" && len(rest) > 0 && !strings.Contains(rest[0], "=") && len(rest) > 1 && strings.Contains(rest[1], "=")) {
			if len(rest) < 1 {
				return nil, fmt.Errorf("line %d: %q", line, text)
			}
			it.name, rest = rest[0], rest[1:]
		} else {
			it.name = "header"
		}
		if len(rest) < 1 {
			return nil, fmt.Errorf("line %d: no bytes", line)
		}
		if it.data, err = hex.DecodeString(rest[0]); err != nil {
			return nil, fmt.Errorf("line %d: %v", line, err)
		}
		for _, kv := range rest[1:] {
			k, v, ok := strings.Cut(kv, "=")
			if !ok {
				return nil, fmt.Errorf("line %d: field %q", line, kv)
			}
			it.order = append(it.order, k)
			it.fields[k] = v
		}
		out = append(out, it)
	}
	return out, sc.Err()
}

func mustItems(t testing.TB, path string) []item {
	t.Helper()
	items, err := readItems(path)
	if err != nil {
		t.Fatalf("fixture: %v", err)
	}
	return items
}

// vector is one protocol_v5.txt frame.
type vector struct {
	frame  []byte
	fields string
}

func readVectors(t testing.TB) map[string]vector {
	t.Helper()
	items, err := os.ReadFile(protocolGolden)
	if err != nil {
		t.Fatalf("protocol golden: %v", err)
	}
	out := map[string]vector{}
	for _, line := range strings.Split(string(items), "\n") {
		if line == "" || strings.HasPrefix(line, "#") {
			continue
		}
		parts := strings.Split(line, " ")
		b, err := hex.DecodeString(parts[1])
		if err != nil {
			t.Fatalf("protocol golden %s: %v", parts[0], err)
		}
		out[parts[0]] = vector{b, strings.Join(parts[2:], " ")}
	}
	return out
}

func headerOf(it item) Header {
	return Header{
		Writer:          WriterID(it.num("writer")),
		ProtocolVersion: uint8(it.num("protocolVersion")),
		Counter:         uint32(it.num("counter")),
		WallClockKnown:  it.num("wallClockKnown") == 1,
		WallClockMs:     it.num("wallClockMs"),
		Identity:        it.get("identity"),
	}
}

func payloadOf(it item) []byte {
	p := it.get("payload")
	if p == "-" {
		return nil
	}
	b, err := hex.DecodeString(p)
	if err != nil {
		panic(fmt.Sprintf("line %d: payload: %v", it.line, err))
	}
	return b
}

// checkCommonWriter encodes the common fixture's headers and record
// framings and returns each mismatch.
func checkCommonWriter(items []item) []string {
	var bad []string
	for _, it := range items {
		var got []byte
		var err error
		switch it.tag {
		case "header":
			got, err = EncodeHeader(headerOf(it))
		case "record":
			got, err = EncodeRecord(Kind(it.num("kind")), uint32(it.num("timeMs")), payloadOf(it))
		default:
			continue
		}
		if err != nil {
			bad = append(bad, fmt.Sprintf("%s: %v", it.name, err))
		} else if !bytes.Equal(got, it.data) {
			bad = append(bad, fmt.Sprintf("%s:\n got %x\nwant %x", it.name, got, it.data))
		}
	}
	return bad
}

var eventCodes = func() map[string]EventCode {
	m := map[string]EventCode{}
	for c := 1; c < 256; c++ {
		if eventPayloadSize(EventCode(c)) > 0 {
			m[EventCode(c).String()] = EventCode(c)
		}
	}
	return m
}()

func byName[T ~uint8](name string, n int) T {
	for v := 1; v <= n; v++ {
		if fmt.Sprint(T(v)) == name {
			return T(v)
		}
	}
	panic("unknown name " + name)
}

func eventOf(it item) Event {
	code, ok := eventCodes[it.get("code")]
	if !ok {
		panic(fmt.Sprintf("line %d: event code %q", it.line, it.get("code")))
	}
	e := Event{Code: code}
	if it.has("action") {
		e.Action = byName[LeaveAction](it.get("action"), 3)
	}
	if it.has("outcome") {
		e.Outcome = byName[LeaveOutcome](it.get("outcome"), 2)
	}
	if it.has("wallClockMs") {
		e.WallClockMs = it.num("wallClockMs")
	}
	if it.has("gesture") {
		e.Gesture = uint8(it.num("gesture"))
	}
	if it.has("count") {
		e.Count = uint32(it.num("count"))
	}
	if it.has("waitedMs") {
		e.WaitedMs = uint16(it.num("waitedMs"))
	}
	if it.has("mode") {
		e.Mode = byName[BootMode](it.get("mode"), 2)
	}
	if it.has("uptimeMs") {
		e.UptimeMs = uint32(it.num("uptimeMs"))
	}
	return e
}

func qualityOf(it item) Quality {
	signal, err := strconv.ParseInt(it.get("signalDbm"), 10, 8)
	if err != nil {
		panic(fmt.Sprintf("line %d: signalDbm: %v", it.line, err))
	}
	return Quality{
		Sent: uint32(it.num("sent")), SendErrors: uint32(it.num("sendErrors")), Invalid: uint32(it.num("invalid")),
		Lost: uint32(it.num("lost")), Late: uint32(it.num("late")), Dropped: uint32(it.num("dropped")),
		Telemetry: uint16(it.num("telemetry")), Pose: uint16(it.num("pose")),
		Diagnostics: uint16(it.num("diagnostics")), CalibrationReport: uint16(it.num("calibrationReport")),
		SignalDbm: int8(signal), SignalKnown: it.num("signalKnown") == 1, OffNetwork: it.num("offNetwork") == 1,
	}
}

// writeHandheldItem writes one record item of the handheld fixture through
// the writer's own calls.
func writeHandheldItem(w *Writer, it item, vectors map[string]vector) error {
	t := uint32(it.num("timeMs"))
	switch it.get("kind") {
	case "robot_frame":
		return w.RobotFrame(t, vectors[it.get("golden")].frame)
	case "sent_frame":
		return w.SentFrame(t, vectors[it.get("golden")].frame)
	case "quality":
		return w.Quality(t, qualityOf(it))
	case "event":
		e := eventOf(it)
		if !it.has("appended") {
			return w.Event(t, e)
		}
		p, err := EncodeEvent(e)
		if err != nil {
			return err
		}
		extra, err := hex.DecodeString(it.get("appended"))
		if err != nil {
			return err
		}
		return w.Record(KindEvent, t, append(p, extra...))
	}
	return w.Record(Kind(it.num("kind")), t, payloadOf(it))
}

// checkHandheldWriter writes the handheld fixture's log with one writer and
// returns each item whose bytes differ.
func checkHandheldWriter(items []item, vectors map[string]vector) []string {
	if len(items) == 0 || items[0].tag != "header" {
		return []string{"the handheld fixture does not start with its header"}
	}
	var buf bytes.Buffer
	w, err := NewWriter(&buf, headerOf(items[0]))
	if err != nil {
		return []string{"header: " + err.Error()}
	}
	var bad []string
	if !bytes.Equal(buf.Bytes(), items[0].data) {
		bad = append(bad, fmt.Sprintf("header:\n got %x\nwant %x", buf.Bytes(), items[0].data))
	}
	for _, it := range items[1:] {
		before := buf.Len()
		if err := writeHandheldItem(w, it, vectors); err != nil {
			bad = append(bad, fmt.Sprintf("%s: %v", it.name, err))
			continue
		}
		if got := buf.Bytes()[before:]; !bytes.Equal(got, it.data) {
			bad = append(bad, fmt.Sprintf("%s:\n got %x\nwant %x", it.name, got, it.data))
		}
	}
	return bad
}

// checkBridgeWriter encodes the bridge fixture's log item by item with one
// writer and returns each item whose bytes differ.
func checkBridgeWriter(items []item, vectors map[string]vector) []string {
	if len(items) == 0 || items[0].tag != "header" {
		return []string{"the bridge fixture does not start with its header"}
	}
	var buf bytes.Buffer
	w, err := NewWriter(&buf, headerOf(items[0]))
	if err != nil {
		return []string{"header: " + err.Error()}
	}
	var bad []string
	if !bytes.Equal(buf.Bytes(), items[0].data) {
		bad = append(bad, fmt.Sprintf("%s:\n got %x\nwant %x", items[0].name, buf.Bytes(), items[0].data))
	}
	for _, it := range items[1:] {
		before := buf.Len()
		if it.get("kind") == "bridge_link_counts" {
			err = w.Record(KindBridgeLinkCounts, uint32(it.num("timeMs")), EncodeBridgeLinkCounts(bridgeLinkCountsOf(it)))
		} else {
			err = writeHandheldItem(w, it, vectors)
		}
		if err != nil {
			bad = append(bad, fmt.Sprintf("%s: %v", it.name, err))
			continue
		}
		if got := buf.Bytes()[before:]; !bytes.Equal(got, it.data) {
			bad = append(bad, fmt.Sprintf("%s:\n got %x\nwant %x", it.name, got, it.data))
		}
	}
	return bad
}

func bridgeLinkCountsOf(it item) BridgeLinkCounts {
	return BridgeLinkCounts{Accepted: uint32(it.num("accepted")), Rejected: uint32(it.num("rejected"))}
}

// handheldLog is the handheld fixture's whole log.
func handheldLog(items []item) []byte {
	var log []byte
	for _, it := range items {
		log = append(log, it.data...)
	}
	return log
}

func TestCommonFixtureWriter(t *testing.T) {
	items := mustItems(t, filepath.Join(goldenDir(), commonFixture))
	for _, m := range checkCommonWriter(items) {
		t.Error(m)
	}
	// The fixture holds what the spec lists.
	var writers [3][2]bool
	var empty, full, zero, max bool
	for _, it := range items {
		switch it.tag {
		case "header":
			if w, k := it.num("writer"), it.num("wallClockKnown"); w >= 1 && w <= 2 && k < 2 {
				writers[w][k] = true
			} else {
				t.Errorf("%s: writer %d, wallClockKnown %d", it.name, w, k)
			}
			empty = empty || it.get("identity") == ""
			full = full || len(it.get("identity")) == MaxIdentity
		case "record":
			zero = zero || len(payloadOf(it)) == 0
			max = max || len(payloadOf(it)) == MaxPayload
		}
	}
	if writers[1] != [2]bool{true, true} || writers[2] != [2]bool{true, true} || !empty || !full || !zero || !max {
		t.Errorf("headers %v, identities empty %v full %v, payloads empty %v max %v", writers, empty, full, zero, max)
	}
}

func TestCommonFixtureReader(t *testing.T) {
	reasons := map[string]bool{}
	for _, it := range mustItems(t, filepath.Join(goldenDir(), commonFixture)) {
		switch it.tag {
		case "header":
			h, size, err := DecodeHeader(it.data)
			if err != nil || size != len(it.data) || h != headerOf(it) {
				t.Errorf("%s: %+v size %d err %v, want %+v size %d", it.name, h, size, err, headerOf(it), len(it.data))
			}
		case "record":
			kind, tm, p, size, err := DecodeRecord(it.data)
			if err != nil || size != len(it.data) || kind != Kind(it.num("kind")) || tm != uint32(it.num("timeMs")) || !bytes.Equal(p, payloadOf(it)) {
				t.Errorf("%s: kind %d time %d payload %x size %d err %v", it.name, kind, tm, p, size, err)
			}
		case "rejected":
			reason := it.get("reason")
			reasons[reason] = true
			checkRejected(t, it, reason)
		default:
			t.Errorf("line %d: unknown item %q", it.line, it.tag)
		}
	}
	for _, r := range []string{"header", "format_version", "cut_off"} {
		if !reasons[r] {
			t.Errorf("no rejected item of reason %s", r)
		}
	}
}

// checkRejected reads a rejected item with a reader of the item's own link
// protocol version, so the item outlives a protocol change.
func checkRejected(t *testing.T, it item, reason string) {
	t.Helper()
	version := uint8(0)
	if len(it.data) > 6 {
		version = it.data[6]
	}
	r, err := newReader(bytes.NewReader(it.data), version)
	switch reason {
	case "header":
		var he *HeaderError
		if !errors.As(err, &he) {
			t.Errorf("%s: err %v, want a header error", it.name, err)
		}
	case "format_version":
		var fe *FormatVersionError
		if !errors.As(err, &fe) || uint64(fe.Version) != it.num("version") {
			t.Errorf("%s: err %v, want format version %d refused", it.name, err, it.num("version"))
		}
	case "cut_off":
		if err != nil {
			t.Fatalf("%s: %v", it.name, err)
		}
		n := 0
		for {
			if _, ok := r.Next(); !ok {
				break
			}
			n++
		}
		if r.End() != EndCutOff || uint64(r.CutOff()) != it.num("offset") || uint64(n) != it.num("records") {
			t.Errorf("%s: %s at %d after %d records, want cut off at %d after %d", it.name, r.End(), r.CutOff(), n, it.num("offset"), it.num("records"))
		}
	default:
		t.Errorf("%s: unknown reason %q", it.name, reason)
	}
}

func TestHandheldFixtureWriter(t *testing.T) {
	items := mustItems(t, filepath.Join(goldenDir(), handheldFixture))
	for _, m := range checkHandheldWriter(items, readVectors(t)) {
		t.Error(m)
	}
}

// renderRecord gives a record's fields as the handheld fixture spells
// them, without the appended bytes the reader ignores.
func renderRecord(rec Record, vectors map[string]vector) string {
	out := []string{"kind=" + rec.Kind.String(), "timeMs=" + strconv.FormatUint(uint64(rec.TimeMs), 10)}
	add := func(k string, v any) { out = append(out, fmt.Sprintf("%s=%v", k, v)) }
	b := func(v bool) int {
		if v {
			return 1
		}
		return 0
	}
	switch rec.Kind {
	case KindRobotFrame, KindSentFrame:
		name := "?"
		for n, v := range vectors {
			if bytes.Equal(v.frame, rec.Raw) && v.fields == strings.Join(protocol.Fields(rec.Frame), " ") {
				name = n
			}
		}
		add("golden", name)
	case KindQuality:
		q := rec.Quality
		add("sent", q.Sent)
		add("sendErrors", q.SendErrors)
		add("invalid", q.Invalid)
		add("lost", q.Lost)
		add("late", q.Late)
		add("dropped", q.Dropped)
		add("telemetry", q.Telemetry)
		add("pose", q.Pose)
		add("diagnostics", q.Diagnostics)
		add("calibrationReport", q.CalibrationReport)
		add("signalDbm", q.SignalDbm)
		add("signalKnown", b(q.SignalKnown))
		add("offNetwork", b(q.OffNetwork))
	case KindBridgeLinkCounts:
		add("accepted", rec.BridgeLinkCounts.Accepted)
		add("rejected", rec.BridgeLinkCounts.Rejected)
	case KindEvent:
		e := rec.Event
		add("code", e.Code)
		switch e.Code {
		case EventLeaveStarted:
			add("action", e.Action)
		case EventLeaveEnded:
			add("action", e.Action)
			add("outcome", e.Outcome)
		case EventResumed:
			add("wallClockMs", e.WallClockMs)
		case EventGestureAccepted, EventGestureRefused:
			add("gesture", e.Gesture)
		case EventRecordsDropped:
			add("count", e.Count)
		case EventSyncTimedOut:
			add("waitedMs", e.WaitedMs)
		case EventBridgeLogStarted:
			add("mode", e.Mode)
			add("uptimeMs", e.UptimeMs)
		}
	}
	return strings.Join(out, " ")
}

func fixtureFields(it item) string {
	var out []string
	for _, k := range it.order {
		if k != "appended" {
			out = append(out, k+"="+it.fields[k])
		}
	}
	return strings.Join(out, " ")
}

func TestHandheldFixtureReader(t *testing.T) {
	items := mustItems(t, filepath.Join(goldenDir(), handheldFixture))
	vectors := readVectors(t)
	r, err := NewReader(bytes.NewReader(handheldLog(items)))
	if err != nil {
		t.Fatal(err)
	}
	if h := r.Header(); h != headerOf(items[0]) {
		t.Errorf("header %+v, want %+v", h, headerOf(items[0]))
	}
	offset := int64(len(items[0].data))
	var want Counts
	kinds := map[Kind]bool{}
	codes := map[EventCode]bool{}
	for _, it := range items[1:] {
		start := offset
		offset += int64(len(it.data))
		if it.get("skipped") == "unknown_kind" {
			want.UnknownKinds++
			continue
		}
		rec, ok := r.Next()
		if !ok {
			t.Fatalf("%s: no record (%s)", it.name, r.End())
		}
		if rec.Offset != start || rec.Size != len(it.data) {
			t.Errorf("%s: offset %d size %d, want %d and %d", it.name, rec.Offset, rec.Size, start, len(it.data))
		}
		if got, wantFields := renderRecord(rec, vectors), fixtureFields(it); got != wantFields {
			t.Errorf("%s:\n got %s\nwant %s", it.name, got, wantFields)
		}
		kinds[rec.Kind] = true
		switch rec.Kind {
		case KindRobotFrame:
			want.RobotFrames++
		case KindSentFrame:
			want.SentFrames++
			if rec.Frame.Type == protocol.TypeCalibrationSet {
				kinds[0] = true // a calibration set among the sent frames
			}
		case KindQuality:
			want.Qualities++
		case KindEvent:
			want.Events++
			codes[rec.Event.Code] = true
		}
	}
	if rec, ok := r.Next(); ok {
		t.Fatalf("record past the fixture's: %+v", rec)
	}
	if r.End() != EndClean || r.Counts() != want {
		t.Errorf("%s, counts %+v, want ended cleanly, %+v", r.End(), r.Counts(), want)
	}
	if !kinds[KindRobotFrame] || !kinds[KindSentFrame] || !kinds[KindQuality] || !kinds[KindEvent] || !kinds[0] || want.UnknownKinds == 0 {
		t.Errorf("the fixture lacks a kind: %v, unknown %d", kinds, want.UnknownKinds)
	}
	for name, c := range eventCodes {
		if c < EventBridgeLogStarted && !codes[c] { // the bridge's codes are the bridge fixture's
			t.Errorf("the fixture has no %s event", name)
		}
	}
}

func TestBridgeFixtureWriter(t *testing.T) {
	items := mustItems(t, filepath.Join(goldenDir(), bridgeFixture))
	for _, m := range checkBridgeWriter(items, readVectors(t)) {
		t.Error(m)
	}
}

// The bridge fixture reads with every record, each with the fixture's
// fields, and a clean end (spec: Bridge fixture).
func TestBridgeFixtureReader(t *testing.T) {
	items := mustItems(t, filepath.Join(goldenDir(), bridgeFixture))
	vectors := readVectors(t)
	r, err := NewReader(bytes.NewReader(handheldLog(items)))
	if err != nil {
		t.Fatal(err)
	}
	if h := r.Header(); h != headerOf(items[0]) || h.Writer != WriterBridge {
		t.Errorf("header %+v, want %+v of the bridge", h, headerOf(items[0]))
	}
	offset := int64(len(items[0].data))
	var want Counts
	for _, it := range items[1:] {
		start := offset
		offset += int64(len(it.data))
		rec, ok := r.Next()
		if !ok {
			t.Fatalf("%s: no record (%s)", it.name, r.End())
		}
		if rec.Offset != start || rec.Size != len(it.data) {
			t.Errorf("%s: offset %d size %d, want %d and %d", it.name, rec.Offset, rec.Size, start, len(it.data))
		}
		if got, wantFields := renderRecord(rec, vectors), fixtureFields(it); got != wantFields {
			t.Errorf("%s:\n got %s\nwant %s", it.name, got, wantFields)
		}
		switch rec.Kind {
		case KindRobotFrame:
			want.RobotFrames++
		case KindSentFrame:
			want.SentFrames++
		case KindBridgeLinkCounts:
			want.BridgeLinkCounts++
		case KindEvent:
			want.Events++
		}
	}
	if rec, ok := r.Next(); ok {
		t.Fatalf("record past the fixture's: %+v", rec)
	}
	if r.End() != EndClean || r.Counts() != want || want.BridgeLinkCounts == 0 || want.Events < 3 {
		t.Errorf("%s, counts %+v, want ended cleanly, %+v", r.End(), r.Counts(), want)
	}
}

// mutateItem returns the fixture text with one byte of the item on line
// changed.
func mutateItem(text string, line int, it item) string {
	lines := strings.Split(text, "\n")
	l := lines[line-1]
	h := hex.EncodeToString(it.data)
	i := strings.Index(l, h)
	pos := i + 2*(len(it.data)/2)
	digit := byte('0')
	if l[pos] == '0' {
		digit = '1'
	}
	lines[line-1] = l[:pos] + string(digit) + l[pos+1:]
	return strings.Join(lines, "\n")
}

// The writer tests fail against a copy of either fixture with one byte of
// any header or record item changed.
func TestWriterChecksCatchOneChangedByte(t *testing.T) {
	vectors := readVectors(t)
	for _, name := range []string{commonFixture, handheldFixture, bridgeFixture} {
		path := filepath.Join(goldenDir(), name)
		text, err := os.ReadFile(path)
		if err != nil {
			t.Fatal(err)
		}
		for _, it := range mustItems(t, path) {
			if it.tag == "rejected" {
				continue // not written by a writer; read by the reader test
			}
			scratch := filepath.Join(t.TempDir(), name)
			if err := os.WriteFile(scratch, []byte(mutateItem(string(text), it.line, it)), 0o644); err != nil {
				t.Fatal(err)
			}
			items := mustItems(t, scratch)
			var bad []string
			switch name {
			case commonFixture:
				bad = checkCommonWriter(items)
			case handheldFixture:
				bad = checkHandheldWriter(items, vectors)
			default:
				bad = checkBridgeWriter(items, vectors)
			}
			if len(bad) == 0 || !strings.HasPrefix(bad[0], it.name+":") {
				t.Errorf("%s: %s with one byte changed passes the writer check (%v)", name, it.name, bad)
			}
		}
	}
}
