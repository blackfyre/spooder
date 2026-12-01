package sessionlog

import (
	"errors"
	"fmt"
	"io"
	"math"
	"time"

	"github.com/blackfyre/spooder/desktop/internal/protocol"
)

// EncodeHeader returns a header's bytes, its CRC included. A header whose
// wall-clock start is not known is written with 0 whatever WallClockMs
// holds.
func EncodeHeader(h Header) ([]byte, error) {
	if len(h.Identity) > MaxIdentity {
		return nil, fmt.Errorf("build identity of %d bytes, at most %d", len(h.Identity), MaxIdentity)
	}
	if !printable(h.Identity) {
		return nil, errors.New("build identity is not printable ASCII")
	}
	b := make([]byte, headerFixedSize+len(h.Identity)+protocol.CRCSize)
	copy(b, Magic)
	b[4] = FormatVersion
	b[5] = byte(h.Writer)
	b[6] = h.ProtocolVersion
	if h.WallClockKnown {
		b[7] = headerFlagWallClock
		le.PutUint64(b[12:], h.WallClockMs)
	}
	le.PutUint32(b[8:], h.Counter)
	b[20] = byte(len(h.Identity))
	copy(b[headerFixedSize:], h.Identity)
	n := headerFixedSize + len(h.Identity)
	le.PutUint16(b[n:], protocol.CRC16(b[:n]))
	return b, nil
}

// appendRecord appends one record's framing to dst.
func appendRecord(dst []byte, kind Kind, timeMs uint32, payload []byte) ([]byte, error) {
	if len(payload) > MaxPayload {
		return dst, fmt.Errorf("record payload of %d bytes, at most %d", len(payload), MaxPayload)
	}
	start := len(dst)
	dst = append(dst, byte(kind), 0, 0, 0, 0, 0, 0)
	le.PutUint16(dst[start+1:], uint16(len(payload)))
	le.PutUint32(dst[start+3:], timeMs)
	dst = append(dst, payload...)
	return le.AppendUint16(dst, protocol.CRC16(dst[start:])), nil
}

// EncodeRecord returns one record's bytes: its kind, length, time, the
// payload as given and the CRC.
func EncodeRecord(kind Kind, timeMs uint32, payload []byte) ([]byte, error) {
	return appendRecord(nil, kind, timeMs, payload)
}

// EncodeQuality returns a quality record's payload.
func EncodeQuality(q Quality) []byte {
	b := make([]byte, 0, QualityPayloadSize)
	for _, v := range []uint32{q.Sent, q.SendErrors, q.Invalid, q.Lost, q.Late, q.Dropped} {
		b = le.AppendUint32(b, v)
	}
	for _, v := range []uint16{q.Telemetry, q.Pose, q.Diagnostics, q.CalibrationReport} {
		b = le.AppendUint16(b, v)
	}
	var flags byte
	if q.SignalKnown {
		flags |= qualityFlagSignalKnown
	}
	if q.OffNetwork {
		flags |= qualityFlagOffNetwork
	}
	return append(b, byte(q.SignalDbm), flags)
}

// EncodeBridgeLinkCounts returns a bridge link counts record's payload.
func EncodeBridgeLinkCounts(c BridgeLinkCounts) []byte {
	return le.AppendUint32(le.AppendUint32(make([]byte, 0, BridgeLinkCountsPayloadSize), c.Accepted), c.Rejected)
}

// EncodeEvent returns an event record's payload: the code and the detail of
// that code. An unknown code is an error.
func EncodeEvent(e Event) ([]byte, error) {
	b := []byte{byte(e.Code)}
	switch e.Code {
	case EventNetworkLost, EventNetworkRegained, EventLogEnd:
	case EventLeaveStarted:
		b = append(b, byte(e.Action))
	case EventLeaveEnded:
		b = append(b, byte(e.Action), byte(e.Outcome))
	case EventResumed:
		b = le.AppendUint64(b, e.WallClockMs)
	case EventGestureAccepted, EventGestureRefused:
		b = append(b, e.Gesture)
	case EventRecordsDropped:
		b = le.AppendUint32(b, e.Count)
	case EventSyncTimedOut:
		b = le.AppendUint16(b, e.WaitedMs)
	case EventBridgeLogStarted:
		b = le.AppendUint32(append(b, byte(e.Mode)), e.UptimeMs)
	default:
		return nil, fmt.Errorf("unknown event code %d", e.Code)
	}
	return b, nil
}

// Millis is a record's time: the milliseconds from the log's start to at on
// the monotonic clock, 0 for an instant before the start, and the largest
// time for one past it (49 days).
func Millis(start, at time.Time) uint32 {
	d := at.Sub(start)
	if d <= 0 {
		return 0
	}
	ms := d.Milliseconds()
	if ms > math.MaxUint32 {
		return math.MaxUint32
	}
	return uint32(ms)
}

// Writer writes a log: the header when made, then one record per call, in
// call order. After a write error every call returns that error.
type Writer struct {
	w   io.Writer
	buf []byte
	err error
}

// NewWriter writes the header to w and returns the writer of its records.
func NewWriter(w io.Writer, h Header) (*Writer, error) {
	b, err := EncodeHeader(h)
	if err != nil {
		return nil, err
	}
	if _, err := w.Write(b); err != nil {
		return nil, err
	}
	return &Writer{w: w, buf: make([]byte, 0, MaxRecordSize)}, nil
}

// Record writes one record with the payload as given.
func (w *Writer) Record(kind Kind, timeMs uint32, payload []byte) error {
	if w.err != nil {
		return w.err
	}
	b, err := appendRecord(w.buf[:0], kind, timeMs, payload)
	if err != nil {
		return err // the record is refused; the log is unharmed
	}
	if _, err := w.w.Write(b); err != nil {
		w.err = err
	}
	return w.err
}

// RobotFrame writes a robot frame record: the frame's bytes as received.
func (w *Writer) RobotFrame(timeMs uint32, frame []byte) error {
	return w.Record(KindRobotFrame, timeMs, frame)
}

// SentFrame writes a sent frame record: the frame's bytes as sent.
func (w *Writer) SentFrame(timeMs uint32, frame []byte) error {
	return w.Record(KindSentFrame, timeMs, frame)
}

// Quality writes a handheld link quality record.
func (w *Writer) Quality(timeMs uint32, q Quality) error {
	return w.Record(KindQuality, timeMs, EncodeQuality(q))
}

// Event writes an event record.
func (w *Writer) Event(timeMs uint32, e Event) error {
	p, err := EncodeEvent(e)
	if err != nil {
		return err
	}
	return w.Record(KindEvent, timeMs, p)
}
