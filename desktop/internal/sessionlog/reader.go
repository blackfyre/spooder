package sessionlog

import (
	"errors"
	"fmt"
	"io"

	"github.com/blackfyre/spooder/desktop/internal/protocol"
)

// HeaderError refuses a file whose header is not a valid version-1 header.
type HeaderError struct{ Reason string }

func (e *HeaderError) Error() string { return "not a valid session log header: " + e.Reason }

// FormatVersionError refuses a log of a higher format version.
type FormatVersionError struct{ Version uint8 }

func (e *FormatVersionError) Error() string {
	return fmt.Sprintf("session log format version %d, this reader reads version %d", e.Version, FormatVersion)
}

// ProtocolVersionError refuses a log written for another link protocol
// version than the reader's.
type ProtocolVersionError struct{ Log, Reader uint8 }

func (e *ProtocolVersionError) Error() string {
	return fmt.Sprintf("log of link protocol version %d, this reader reads version %d", e.Log, e.Reader)
}

// DecodeHeader decodes the header at the start of b and returns it with its
// size. It does not check the link protocol version.
func DecodeHeader(b []byte) (Header, int, error) {
	if m := min(len(b), len(Magic)); string(b[:m]) != Magic[:m] {
		return Header{}, 0, &HeaderError{"no SPLG magic"}
	}
	if len(b) > 4 {
		switch v := b[4]; {
		case v > FormatVersion:
			return Header{}, 0, &FormatVersionError{v}
		case v < FormatVersion:
			return Header{}, 0, &HeaderError{fmt.Sprintf("format version %d", v)}
		}
	}
	if len(b) < headerFixedSize {
		return Header{}, 0, &HeaderError{"cut short"}
	}
	idLen := int(b[20])
	if idLen > MaxIdentity {
		return Header{}, 0, &HeaderError{fmt.Sprintf("build identity of %d bytes, at most %d", idLen, MaxIdentity)}
	}
	n := headerFixedSize + idLen
	if len(b) < n+protocol.CRCSize {
		return Header{}, 0, &HeaderError{"cut short"}
	}
	if protocol.CRC16(b[:n]) != le.Uint16(b[n:]) {
		return Header{}, 0, &HeaderError{"CRC mismatch"}
	}
	h := Header{
		Writer:          WriterID(b[5]),
		ProtocolVersion: b[6],
		Counter:         le.Uint32(b[8:]),
		WallClockKnown:  b[7]&headerFlagWallClock != 0,
		WallClockMs:     le.Uint64(b[12:]),
		Identity:        string(b[headerFixedSize:n]),
	}
	if !printable(h.Identity) {
		return Header{}, 0, &HeaderError{"build identity is not printable ASCII"}
	}
	return h, n + protocol.CRCSize, nil
}

// errBadRecord is a record that runs past its length limit or fails its
// CRC; errShortRecord one that runs past the end of the input.
var (
	errBadRecord   = errors.New("bad record")
	errShortRecord = errors.New("record runs past the end")
)

// DecodeRecord decodes the record framing at the start of b: its kind,
// time and payload (a slice of b), and its size.
func DecodeRecord(b []byte) (kind Kind, timeMs uint32, payload []byte, size int, err error) {
	if len(b) < 3 {
		return 0, 0, nil, 0, errShortRecord
	}
	n := int(le.Uint16(b[1:]))
	if n > MaxPayload {
		return 0, 0, nil, 0, errBadRecord
	}
	size = RecordOverhead + n
	if len(b) < size {
		return 0, 0, nil, 0, errShortRecord
	}
	if protocol.CRC16(b[:RecordHeaderSize+n]) != le.Uint16(b[RecordHeaderSize+n:]) {
		return 0, 0, nil, 0, errBadRecord
	}
	return Kind(b[0]), le.Uint32(b[3:]), b[RecordHeaderSize : RecordHeaderSize+n], size, nil
}

// Record is one record read; only the fields of its Kind are meaningful.
type Record struct {
	Kind   Kind
	Offset int64 // of the record's first byte in the file
	Size   int   // the record's bytes, framing included
	TimeMs uint32
	// Robot and sent frames: the frame's bytes (owned by the record) and
	// its decoding.
	Raw              []byte
	Frame            protocol.Frame
	Quality          Quality
	BridgeLinkCounts BridgeLinkCounts
	Event            Event
}

// Counts are the records a reader has read, by kind, and those it skipped.
type Counts struct {
	RobotFrames, SentFrames, Qualities, Events int
	BridgeLinkCounts                           int
	UnknownKinds                               int // records of a kind the reader does not know
	UnknownEvents                              int // events of a code the reader does not know
	ShortPayloads                              int // known payloads shorter than their layout
	InvalidFrames                              int // frame records whose payload is not exactly one valid frame of their kind
}

// Skipped is every record skipped.
func (c Counts) Skipped() int {
	return c.UnknownKinds + c.UnknownEvents + c.ShortPayloads + c.InvalidFrames
}

// End is how reading a log ended.
type End int

const (
	EndReading End = iota // not at the end yet
	EndClean              // the last record is the log end event
	EndCutOff             // damage, or the end of the file without the log end event
	EndFailed             // reading the input failed (Err)
)

func (e End) String() string {
	switch e {
	case EndReading:
		return "reading"
	case EndClean:
		return "ended cleanly"
	case EndCutOff:
		return "cut off"
	case EndFailed:
		return "failed"
	}
	return fmt.Sprintf("End(%d)", int(e))
}

// Reader reads a log: the header when made, then one record per Next call,
// until the end of the input or the first record that runs past it or
// fails its CRC. It holds at most one record's bytes; give it a buffered
// input for speed.
type Reader struct {
	r      io.Reader
	header Header
	buf    [MaxRecordSize]byte
	held   int   // bytes of buf held, undecided
	offset int64 // of the next record
	counts Counts
	// lastLogEnd: the last record framing read is the log end event.
	lastLogEnd bool
	end        End
	cutOff     int64 // EndCutOff: the offset where reading stopped
	err        error // EndFailed: the input's error
}

// NewReader reads and checks the header: the reader refuses a file whose
// header is not a valid version-1 header, of a higher format version, or of
// another link protocol version than protocol.Version.
func NewReader(r io.Reader) (*Reader, error) {
	return newReader(r, protocol.Version)
}

func newReader(r io.Reader, protocolVersion uint8) (*Reader, error) {
	rd := &Reader{r: r}
	// Read the fixed part, then the identity and CRC, each as far as the
	// input goes, so DecodeHeader names what is wrong.
	n, err := io.ReadFull(r, rd.buf[:headerFixedSize])
	if err != nil && !isEOF(err) {
		return nil, err
	}
	b := rd.buf[:n]
	if n == headerFixedSize {
		idLen := int(b[20])
		if idLen <= MaxIdentity {
			m, err := io.ReadFull(r, rd.buf[n:n+idLen+protocol.CRCSize])
			if err != nil && !isEOF(err) {
				return nil, err
			}
			b = rd.buf[:n+m]
		}
	}
	h, size, err := DecodeHeader(b)
	if err != nil {
		return nil, err
	}
	if h.ProtocolVersion != protocolVersion {
		return nil, &ProtocolVersionError{Log: h.ProtocolVersion, Reader: protocolVersion}
	}
	rd.header = h
	rd.offset = int64(size)
	return rd, nil
}

func isEOF(err error) bool { return err == io.EOF || err == io.ErrUnexpectedEOF }

// Header is the log's header.
func (r *Reader) Header() Header { return r.header }

// Counts are the records read and skipped so far.
func (r *Reader) Counts() Counts { return r.counts }

// End is how reading ended, EndReading until Next has returned false.
func (r *Reader) End() End { return r.end }

// CutOff is the byte offset where reading stopped, for EndCutOff: the first
// damaged record's, or the file's end.
func (r *Reader) CutOff() int64 { return r.cutOff }

// Err is the input's error, for EndFailed.
func (r *Reader) Err() error { return r.err }

// finish is the only writer of the end state.
func (r *Reader) finish(e End, cutOff int64, err error) {
	if r.end != EndReading {
		return
	}
	r.end = e
	switch e {
	case EndCutOff:
		r.cutOff = cutOff
	case EndFailed:
		r.err = err
	}
	r.held = 0
}

// Next returns the next record a reader knows, skipping and counting the
// others, and false at the end (End says which).
func (r *Reader) Next() (Record, bool) {
	for r.end == EndReading {
		rec, ok, done := r.step()
		if done {
			return Record{}, false
		}
		if ok {
			return rec, true
		}
	}
	return Record{}, false
}

// step reads one record framing: done at the end, ok when it is a record
// the reader returns.
func (r *Reader) step() (rec Record, ok, done bool) {
	start := r.offset
	n, err := io.ReadFull(r.r, r.buf[:RecordHeaderSize])
	r.held = n
	if n == 0 && err == io.EOF {
		if r.lastLogEnd {
			r.finish(EndClean, 0, nil)
		} else {
			r.finish(EndCutOff, start, nil)
		}
		return Record{}, false, true
	}
	if err != nil && !isEOF(err) {
		r.finish(EndFailed, 0, err)
		return Record{}, false, true
	}
	if n == RecordHeaderSize {
		if size := int(le.Uint16(r.buf[1:])); size <= MaxPayload {
			m, err := io.ReadFull(r.r, r.buf[n:RecordOverhead+size])
			r.held = n + m
			if err != nil && !isEOF(err) {
				r.finish(EndFailed, 0, err)
				return Record{}, false, true
			}
		}
	}
	kind, t, payload, size, err := DecodeRecord(r.buf[:r.held])
	if err != nil {
		r.finish(EndCutOff, start, nil)
		return Record{}, false, true
	}
	r.offset += int64(size)
	r.held = 0
	rec = Record{Kind: kind, Offset: start, Size: size, TimeMs: t}
	r.lastLogEnd = kind == KindEvent && len(payload) >= 1 && EventCode(payload[0]) == EventLogEnd
	return rec, r.decode(&rec, payload), false
}

// decode fills in a record's fields from its payload, counting it, and
// reports whether it is returned.
func (r *Reader) decode(rec *Record, p []byte) bool {
	switch rec.Kind {
	case KindRobotFrame, KindSentFrame:
		f, ok := oneFrame(p)
		if !ok || rec.Kind == KindRobotFrame && !robotType(f.Type) {
			r.counts.InvalidFrames++
			return false
		}
		rec.Frame = f
		rec.Raw = append([]byte(nil), p...)
		if rec.Kind == KindRobotFrame {
			r.counts.RobotFrames++
		} else {
			r.counts.SentFrames++
		}
		return true
	case KindQuality:
		if len(p) < QualityPayloadSize {
			r.counts.ShortPayloads++
			return false
		}
		rec.Quality = decodeQuality(p)
		r.counts.Qualities++
		return true
	case KindBridgeLinkCounts:
		if len(p) < BridgeLinkCountsPayloadSize {
			r.counts.ShortPayloads++
			return false
		}
		rec.BridgeLinkCounts = BridgeLinkCounts{Accepted: le.Uint32(p[0:]), Rejected: le.Uint32(p[4:])}
		r.counts.BridgeLinkCounts++
		return true
	case KindEvent:
		if len(p) < 1 {
			r.counts.ShortPayloads++
			return false
		}
		code := EventCode(p[0])
		size := eventPayloadSize(code)
		if size < 0 {
			r.counts.UnknownEvents++
			return false
		}
		if len(p) < size {
			r.counts.ShortPayloads++
			return false
		}
		rec.Event = decodeEvent(code, p)
		r.counts.Events++
		return true
	}
	r.counts.UnknownKinds++
	return false
}

// oneFrame decodes a payload that must be exactly one valid link frame and
// nothing else, as the handheld's receiver takes a datagram.
func oneFrame(b []byte) (protocol.Frame, bool) {
	stray := 0
	d := protocol.Decoder{Discard: func(byte) { stray++ }}
	for _, x := range b {
		d.Push(x)
	}
	f, ok := d.Next()
	if !ok || stray != 0 || d.Pending() != 0 || d.Discarded() != 0 || d.Valid() != 1 {
		return protocol.Frame{}, false
	}
	return f, true
}

// robotType tells a frame type the robot sends.
func robotType(t protocol.FrameType) bool {
	switch t {
	case protocol.TypeTelemetry, protocol.TypeCalibrationReport, protocol.TypePose, protocol.TypeDiagnostics:
		return true
	}
	return false
}

func decodeQuality(p []byte) Quality {
	flags := p[33]
	return Quality{
		Sent: le.Uint32(p[0:]), SendErrors: le.Uint32(p[4:]), Invalid: le.Uint32(p[8:]),
		Lost: le.Uint32(p[12:]), Late: le.Uint32(p[16:]), Dropped: le.Uint32(p[20:]),
		Telemetry: le.Uint16(p[24:]), Pose: le.Uint16(p[26:]),
		Diagnostics: le.Uint16(p[28:]), CalibrationReport: le.Uint16(p[30:]),
		SignalDbm:   int8(p[32]),
		SignalKnown: flags&qualityFlagSignalKnown != 0,
		OffNetwork:  flags&qualityFlagOffNetwork != 0,
	}
}

func decodeEvent(code EventCode, p []byte) Event {
	e := Event{Code: code}
	switch code {
	case EventLeaveStarted:
		e.Action = LeaveAction(p[1])
	case EventLeaveEnded:
		e.Action, e.Outcome = LeaveAction(p[1]), LeaveOutcome(p[2])
	case EventResumed:
		e.WallClockMs = le.Uint64(p[1:])
	case EventGestureAccepted, EventGestureRefused:
		e.Gesture = p[1]
	case EventRecordsDropped:
		e.Count = le.Uint32(p[1:])
	case EventSyncTimedOut:
		e.WaitedMs = le.Uint16(p[1:])
	case EventBridgeLogStarted:
		e.Mode, e.UptimeMs = BootMode(p[1]), le.Uint32(p[2:])
	}
	return e
}
