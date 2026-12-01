package sessionlog

import (
	"bytes"
	"errors"
	"math"
	"path/filepath"
	"strconv"
	"strings"
	"testing"
	"testing/iotest"
	"time"

	"github.com/blackfyre/spooder/desktop/internal/protocol"
)

func testHeader() Header {
	return Header{Writer: WriterHandheld, ProtocolVersion: protocol.Version, Counter: 3, Identity: "test"}
}

func readAll(t *testing.T, r *Reader) []Record {
	t.Helper()
	var out []Record
	for {
		rec, ok := r.Next()
		if !ok {
			return out
		}
		out = append(out, rec)
	}
}

func mustWriter(t *testing.T, buf *bytes.Buffer, h Header) *Writer {
	t.Helper()
	w, err := NewWriter(buf, h)
	if err != nil {
		t.Fatal(err)
	}
	return w
}

func mustNoErr(t *testing.T, errs ...error) {
	t.Helper()
	for _, err := range errs {
		if err != nil {
			t.Fatal(err)
		}
	}
}

// Every prefix of the handheld fixture's log: shorter than its header it is
// refused, otherwise it reads as cut off at the first record not wholly in
// it, with every record before; the whole log ends cleanly.
func TestEveryPrefixReadsCutOff(t *testing.T) {
	items := mustItems(t, filepath.Join(goldenDir(), handheldFixture))
	log := handheldLog(items)
	hsize := len(items[0].data)
	type span struct {
		start, end int
		returned   bool
	}
	var spans []span
	off := hsize
	for _, it := range items[1:] {
		spans = append(spans, span{off, off + len(it.data), it.get("skipped") == ""})
		off += len(it.data)
	}
	for p := 0; p <= len(log); p++ {
		r, err := NewReader(bytes.NewReader(log[:p]))
		if p < hsize {
			var he *HeaderError
			if !errors.As(err, &he) {
				t.Fatalf("prefix %d: err %v, want the header refused", p, err)
			}
			continue
		}
		if err != nil {
			t.Fatalf("prefix %d: %v", p, err)
		}
		recs := readAll(t, r)
		wantN, cut := 0, int64(-1)
		for _, s := range spans {
			if s.end > p {
				cut = int64(s.start)
				break
			}
			if s.returned {
				wantN++
			}
		}
		if len(recs) != wantN {
			t.Fatalf("prefix %d: %d records, want %d", p, len(recs), wantN)
		}
		if p == len(log) {
			if r.End() != EndClean {
				t.Fatalf("whole log: %s", r.End())
			}
			continue
		}
		if r.End() != EndCutOff || r.CutOff() != cut {
			t.Fatalf("prefix %d: %s at %d, want cut off at %d", p, r.End(), r.CutOff(), cut)
		}
	}
}

// A record in the middle with a payload byte changed stops the reading
// there: the records before are kept, nothing after is read.
func TestTornRecordStopsReading(t *testing.T) {
	items := mustItems(t, filepath.Join(goldenDir(), handheldFixture))
	log := handheldLog(items)
	off, n := len(items[0].data), 0
	for _, it := range items[1:] {
		if it.name == "pose" {
			break
		}
		off += len(it.data)
		n++
	}
	log[off+RecordHeaderSize+10] ^= 0x01
	r, err := NewReader(bytes.NewReader(log))
	if err != nil {
		t.Fatal(err)
	}
	recs := readAll(t, r)
	if len(recs) != n || r.End() != EndCutOff || r.CutOff() != int64(off) {
		t.Fatalf("%d records, %s at %d; want %d, cut off at %d", len(recs), r.End(), r.CutOff(), n, off)
	}
}

// Unknown kinds and codes, short known payloads and frame records that are
// not exactly one valid frame of their kind are skipped and counted; the
// records around them are read.
func TestSkippedRecordsCounted(t *testing.T) {
	v := readVectors(t)
	tel := v["telemetry_calibrate_usb"].frame
	cmd := v["command_walk"].frame
	var buf bytes.Buffer
	w := mustWriter(t, &buf, testHeader())
	mustNoErr(t,
		w.RobotFrame(40, tel),
		w.Record(200, 41, []byte{1, 2, 3}),                               // unknown kind between two robot frames
		w.RobotFrame(80, tel),                                            //
		w.Record(KindEvent, 81, []byte{200}),                             // unknown code (the bridge's)
		w.Record(KindEvent, 82, []byte{11, 1}),                           // unknown code (unallocated)
		w.Record(KindEvent, 83, nil),                                     // no code
		w.Record(KindEvent, 84, []byte{byte(EventRecordsDropped), 1, 2}), // short count
		w.Record(KindEvent, 85, []byte{byte(EventResumed), 1}),           // short wall clock
		w.Record(KindQuality, 86, make([]byte, QualityPayloadSize-1)),
		w.Record(KindRobotFrame, 87, cmd),                                // a command is no robot frame
		w.Record(KindRobotFrame, 88, append(tel[:len(tel):len(tel)], 0)), // a byte after the frame
		w.Record(KindSentFrame, 89, cmd[:len(cmd)-1]),                    // cut short
		w.Record(KindSentFrame, 90, nil),                                 // empty
		w.SentFrame(91, cmd),
		w.Event(92, Event{Code: EventLogEnd}),
	)
	r, err := NewReader(bytes.NewReader(buf.Bytes()))
	if err != nil {
		t.Fatal(err)
	}
	recs := readAll(t, r)
	var times []string
	for _, rec := range recs {
		times = append(times, strconv.Itoa(int(rec.TimeMs)))
	}
	if strings.Join(times, " ") != "40 80 91 92" {
		t.Errorf("records at %v, want 40 80 91 92", times)
	}
	want := Counts{RobotFrames: 2, SentFrames: 1, Events: 1, UnknownKinds: 1, UnknownEvents: 2, ShortPayloads: 4, InvalidFrames: 4}
	if r.Counts() != want || r.Counts().Skipped() != 11 || r.End() != EndClean {
		t.Errorf("counts %+v (%d skipped), %s; want %+v, ended cleanly", r.Counts(), r.Counts().Skipped(), r.End(), want)
	}
}

// A bridge link counts record of 7 bytes and a bridge log started event
// that stops before its time since power-up are skipped and counted; the
// whole ones around them are read (spec: Short bridge payloads).
func TestShortBridgePayloads(t *testing.T) {
	h := testHeader()
	h.Writer = WriterBridge
	counts := EncodeBridgeLinkCounts(BridgeLinkCounts{Accepted: 1042, Rejected: 3})
	started, err := EncodeEvent(Event{Code: EventBridgeLogStarted, Mode: BootSetup, UptimeMs: 70000})
	mustNoErr(t, err)
	var buf bytes.Buffer
	w := mustWriter(t, &buf, h)
	mustNoErr(t,
		w.Record(KindEvent, 0, started),
		w.Record(KindBridgeLinkCounts, 1, counts[:BridgeLinkCountsPayloadSize-1]),
		w.Record(KindEvent, 2, started[:5]),
		w.Record(KindBridgeLinkCounts, 3, counts),
		w.Event(4, Event{Code: EventLogEnd}),
	)
	r, err := NewReader(bytes.NewReader(buf.Bytes()))
	if err != nil {
		t.Fatal(err)
	}
	recs := readAll(t, r)
	if len(recs) != 3 || recs[0].Event != (Event{Code: EventBridgeLogStarted, Mode: BootSetup, UptimeMs: 70000}) ||
		recs[1].TimeMs != 3 || recs[1].BridgeLinkCounts != (BridgeLinkCounts{Accepted: 1042, Rejected: 3}) {
		t.Fatalf("records %+v", recs)
	}
	want := Counts{BridgeLinkCounts: 1, Events: 2, ShortPayloads: 2}
	if r.Counts() != want || r.Counts().Skipped() != 2 || r.End() != EndClean {
		t.Errorf("counts %+v (%d skipped), %s; want %+v, ended cleanly", r.Counts(), r.Counts().Skipped(), r.End(), want)
	}
}

// Bytes appended to a known payload are ignored.
func TestAppendedBytesIgnored(t *testing.T) {
	var buf bytes.Buffer
	w := mustWriter(t, &buf, testHeader())
	q := Quality{Sent: 7, Telemetry: 25, SignalDbm: -60, SignalKnown: true, OffNetwork: true}
	mustNoErr(t, w.Record(KindQuality, 1, append(EncodeQuality(q), 9, 9, 9)),
		w.Record(KindEvent, 2, []byte{byte(EventGestureRefused), 4, 0xFF}))
	r, err := NewReader(bytes.NewReader(buf.Bytes()))
	if err != nil {
		t.Fatal(err)
	}
	recs := readAll(t, r)
	if len(recs) != 2 || recs[0].Quality != q || recs[1].Event != (Event{Code: EventGestureRefused, Gesture: 4}) {
		t.Fatalf("records %+v", recs)
	}
}

// A log of another link protocol version is refused, naming both versions.
func TestOtherProtocolVersionRefused(t *testing.T) {
	h := testHeader()
	h.ProtocolVersion = protocol.Version - 1
	var buf bytes.Buffer
	w := mustWriter(t, &buf, h)
	mustNoErr(t, w.Event(1, Event{Code: EventLogEnd}))
	r, err := NewReader(bytes.NewReader(buf.Bytes()))
	var pe *ProtocolVersionError
	if r != nil || !errors.As(err, &pe) || pe.Log != protocol.Version-1 || pe.Reader != protocol.Version {
		t.Fatalf("reader %v err %v, want refused naming %d and %d", r, err, protocol.Version-1, protocol.Version)
	}
	msg := err.Error()
	if !strings.Contains(msg, "version "+strconv.Itoa(protocol.Version-1)) || !strings.Contains(msg, "version "+strconv.Itoa(protocol.Version)) {
		t.Errorf("error %q does not name both versions", msg)
	}
}

// A time earlier than the record before it is read in order, not as damage.
func TestTimeSteppingBack(t *testing.T) {
	v := readVectors(t)
	var buf bytes.Buffer
	w := mustWriter(t, &buf, testHeader())
	mustNoErr(t, w.SentFrame(1001, v["command_walk"].frame), w.RobotFrame(1000, v["telemetry_calibrate_usb"].frame),
		w.Event(1002, Event{Code: EventLogEnd}))
	r, err := NewReader(bytes.NewReader(buf.Bytes()))
	if err != nil {
		t.Fatal(err)
	}
	recs := readAll(t, r)
	if len(recs) != 3 || recs[0].TimeMs != 1001 || recs[0].Kind != KindSentFrame || recs[1].TimeMs != 1000 || recs[1].Kind != KindRobotFrame {
		t.Fatalf("records %+v", recs)
	}
	if r.End() != EndClean {
		t.Errorf("%s, want ended cleanly", r.End())
	}
}

// Without the log end event, an undamaged log reads as cut off at the
// file's end.
func TestNoLogEndCutOffAtEnd(t *testing.T) {
	v := readVectors(t)
	var buf bytes.Buffer
	w := mustWriter(t, &buf, testHeader())
	mustNoErr(t, w.RobotFrame(40, v["telemetry_calibrate_usb"].frame))
	r, err := NewReader(bytes.NewReader(buf.Bytes()))
	if err != nil {
		t.Fatal(err)
	}
	if recs := readAll(t, r); len(recs) != 1 || r.End() != EndCutOff || r.CutOff() != int64(buf.Len()) {
		t.Errorf("%d records, %s at %d, want 1, cut off at the end, %d", len(recs), r.End(), r.CutOff(), buf.Len())
	}
}

// The log end event counts as the end only as the last record.
func TestLogEndOnlyLast(t *testing.T) {
	var buf bytes.Buffer
	w := mustWriter(t, &buf, testHeader())
	mustNoErr(t, w.Event(1, Event{Code: EventLogEnd}), w.Record(200, 2, nil))
	r, err := NewReader(bytes.NewReader(buf.Bytes()))
	if err != nil {
		t.Fatal(err)
	}
	readAll(t, r)
	if r.End() != EndCutOff {
		t.Errorf("%s, want cut off: an unknown record follows the log end", r.End())
	}
}

func TestHeaderRefusals(t *testing.T) {
	good, err := EncodeHeader(testHeader())
	if err != nil {
		t.Fatal(err)
	}
	withCRC := func(edit func(b []byte) []byte) []byte {
		b := edit(append([]byte(nil), good[:len(good)-2]...))
		return le.AppendUint16(b, protocol.CRC16(b))
	}
	cases := map[string][]byte{
		"empty":            nil,
		"magic only":       []byte("SPLG"),
		"other file":       []byte("hello, world, this is text"),
		"format version 0": withCRC(func(b []byte) []byte { b[4] = 0; return b }),
		"identity 65":      withCRC(func(b []byte) []byte { b[20] = 65; return append(b, make([]byte, 61)...) }),
		"not printable":    withCRC(func(b []byte) []byte { b[21] = 0x07; return b }),
		"cut in identity":  good[:len(good)-3],
	}
	for name, b := range cases {
		var he *HeaderError
		if _, err := NewReader(bytes.NewReader(b)); !errors.As(err, &he) {
			t.Errorf("%s: err %v, want a header error", name, err)
		}
	}
	if _, err := NewReader(bytes.NewReader(good)); err != nil {
		t.Errorf("good header: %v", err)
	}
}

// Reading through an input that returns a byte at a time gives the same
// records.
func TestOneByteReads(t *testing.T) {
	items := mustItems(t, filepath.Join(goldenDir(), handheldFixture))
	r, err := NewReader(iotest.OneByteReader(bytes.NewReader(handheldLog(items))))
	if err != nil {
		t.Fatal(err)
	}
	if n := len(readAll(t, r)); n != len(items)-2 || r.End() != EndClean {
		t.Fatalf("%d records, %s; want %d, ended cleanly", n, r.End(), len(items)-2)
	}
}

// An input error ends the reading as failed, not as cut off.
func TestInputErrorFails(t *testing.T) {
	good, _ := EncodeHeader(testHeader())
	boom := errors.New("boom")
	r, err := NewReader(iotest.DataErrReader(&errAfter{data: good, err: boom}))
	if err != nil {
		t.Fatal(err)
	}
	readAll(t, r)
	if r.End() != EndFailed || !errors.Is(r.Err(), boom) {
		t.Fatalf("%s, err %v", r.End(), r.Err())
	}
}

type errAfter struct {
	data []byte
	err  error
}

func (e *errAfter) Read(p []byte) (int, error) {
	if len(e.data) == 0 {
		return 0, e.err
	}
	n := copy(p, e.data)
	e.data = e.data[n:]
	return n, nil
}

func TestWriterRefusals(t *testing.T) {
	if _, err := EncodeHeader(Header{Identity: strings.Repeat("x", MaxIdentity+1)}); err == nil {
		t.Error("identity of 65 bytes accepted")
	}
	if _, err := EncodeHeader(Header{Identity: "caf\xc3\xa9"}); err == nil {
		t.Error("non-ASCII identity accepted")
	}
	if _, err := EncodeRecord(1, 0, make([]byte, MaxPayload+1)); err == nil {
		t.Error("payload of 1025 bytes accepted")
	}
	if _, err := EncodeEvent(Event{Code: 11}); err == nil {
		t.Error("unknown event code encoded")
	}
	// A header without a known clock writes 0.
	b, _ := EncodeHeader(Header{WallClockMs: 1234})
	if h, _, err := DecodeHeader(b); err != nil || h.WallClockKnown || h.WallClockMs != 0 {
		t.Errorf("header %+v err %v, want the clock unknown and 0", h, err)
	}
}

// A write error stops the writer: every later call returns it and writes
// nothing.
func TestWriterStopsAtWriteError(t *testing.T) {
	fw := &failingWriter{after: 1}
	w, err := NewWriter(fw, testHeader())
	if err != nil {
		t.Fatal(err)
	}
	if err := w.Event(1, Event{Code: EventNetworkLost}); err == nil {
		t.Fatal("write error not returned")
	}
	if err := w.Event(2, Event{Code: EventLogEnd}); err == nil || fw.calls != 2 {
		t.Fatalf("err %v after %d writes, want the error again and no write", err, fw.calls)
	}
}

type failingWriter struct{ after, calls int }

func (f *failingWriter) Write(p []byte) (int, error) {
	f.calls++
	if f.calls > f.after {
		return 0, errors.New("card full")
	}
	return len(p), nil
}

func TestMillis(t *testing.T) {
	start := time.Now()
	cases := []struct {
		at   time.Time
		want uint32
	}{
		{start.Add(-time.Second), 0},
		{start, 0},
		{start.Add(1234 * time.Millisecond), 1234},
		{start.Add(1234*time.Millisecond + 999*time.Microsecond), 1234},
		{start.Add(50 * 24 * time.Hour), math.MaxUint32},
	}
	for _, c := range cases {
		if got := Millis(start, c.at); got != c.want {
			t.Errorf("Millis(%v) = %d, want %d", c.at.Sub(start), got, c.want)
		}
	}
}
