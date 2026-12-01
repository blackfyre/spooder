package sessionlog

import (
	"bytes"
	"errors"
	"io"
	"path/filepath"
	"testing"
	"testing/iotest"

	"github.com/blackfyre/spooder/desktop/internal/protocol"
)

// The fuzz test of the reader (openspec session-log, "Fuzzed log reader").
// The seed corpus runs in every `go test`; `mise run fuzz` adds random
// inputs.

// readerSeeds are the fixtures' logs, the handheld and bridge logs'
// truncations and short bridge payloads.
func readerSeeds(tb testing.TB) [][]byte {
	common := mustItems(tb, filepath.Join(goldenDir(), commonFixture))
	handheld := mustItems(tb, filepath.Join(goldenDir(), handheldFixture))
	log := handheldLog(handheld)
	bridgeItems := mustItems(tb, filepath.Join(goldenDir(), bridgeFixture))
	seeds := [][]byte{log, handheldLog(bridgeItems)}
	var hdr []byte
	for _, it := range common {
		switch it.tag {
		case "header":
			seeds = append(seeds, it.data)
			if hdr == nil {
				hdr = it.data
			}
		case "record":
			seeds = append(seeds, append(append([]byte(nil), hdr...), it.data...))
		case "rejected":
			seeds = append(seeds, it.data)
		}
	}
	// Two maximum-length records after a header: more than one record's
	// bytes, so a reader that reads ahead fails the replay.
	var max []byte
	for _, it := range common {
		if it.name == "record_max_payload_max_time" {
			max = it.data
		}
	}
	end, _ := EncodeRecord(KindEvent, 1, []byte{byte(EventLogEnd)})
	seeds = append(seeds, bytes.Join([][]byte{hdr, max, max, end}, nil))
	// A short bridge link counts payload and a short bridge log started
	// event after a header.
	shortCounts, _ := EncodeRecord(KindBridgeLinkCounts, 1, make([]byte, BridgeLinkCountsPayloadSize-1))
	shortStarted, _ := EncodeRecord(KindEvent, 0, []byte{byte(EventBridgeLogStarted), byte(BootWiFiDrive), 1})
	seeds = append(seeds, bytes.Join([][]byte{hdr, shortCounts, end}, nil), bytes.Join([][]byte{hdr, shortStarted, end}, nil))
	// Truncations of the handheld and bridge logs: inside the header, at
	// every record's start and 5 bytes into it.
	for _, items := range [][]item{handheld, bridgeItems} {
		whole := handheldLog(items)
		seeds = append(seeds, whole[:10])
		off := len(items[0].data)
		for _, it := range items[1:] {
			seeds = append(seeds, whole[:off], whole[:off+5])
			off += len(it.data)
		}
	}
	return seeds
}

// framing walks the records after the header independently of the reader:
// the offsets of the framings that pass, where the walk stopped, and
// whether the last good framing is the log end event.
func framing(data []byte, start int) (good []int, stop int, logEnd bool) {
	off := start
	for off < len(data) {
		rest := data[off:]
		if len(rest) < RecordHeaderSize {
			return good, off, false
		}
		n := int(rest[1]) | int(rest[2])<<8
		size := RecordHeaderSize + n + protocol.CRCSize
		if n > MaxPayload || len(rest) < size {
			return good, off, false
		}
		if protocol.CRC16(rest[:RecordHeaderSize+n]) != uint16(rest[RecordHeaderSize+n])|uint16(rest[RecordHeaderSize+n+1])<<8 {
			return good, off, false
		}
		good = append(good, off)
		logEnd = rest[0] == byte(KindEvent) && n >= 1 && rest[RecordHeaderSize] == byte(EventLogEnd)
		off += size
	}
	return good, off, logEnd
}

// checkReader runs the fuzz properties on one input.
func checkReader(t *testing.T, data []byte, oneByte bool) {
	counted := &countingReader{r: bytes.NewReader(data)}
	var in io.Reader = counted
	if oneByte {
		in = iotest.OneByteReader(in)
	}
	r, err := NewReader(in)
	if err != nil {
		var he *HeaderError
		var fe *FormatVersionError
		var pe *ProtocolVersionError
		if !errors.As(err, &he) && !errors.As(err, &fe) && !errors.As(err, &pe) {
			t.Fatalf("refused with %T %v", err, err)
		}
		return
	}
	_, hsize, err := DecodeHeader(data)
	if err != nil {
		t.Fatalf("reader accepted a header DecodeHeader refuses: %v", err)
	}
	good, stop, logEnd := framing(data, hsize)
	isGood := map[int]bool{}
	for _, o := range good {
		isGood[o] = true
	}
	// The bytes taken from the input past the last record decided (read,
	// skipped or found bad) are the undecided bytes the reader holds.
	undecided := func(decided int64) {
		if held := counted.n - decided; held < 0 || held > MaxRecordSize {
			t.Fatalf("%d bytes read past offset %d, more than one record (%d)", held, decided, MaxRecordSize)
		}
	}
	undecided(int64(hsize))
	last := int64(-1)
	n := 0
	for {
		rec, ok := r.Next()
		if !ok {
			break
		}
		undecided(rec.Offset + int64(rec.Size))
		n++
		if rec.Offset <= last || !isGood[int(rec.Offset)] || rec.Offset+int64(rec.Size) > int64(len(data)) {
			t.Fatalf("record at %d (%d bytes) after %d: not a whole good record in order", rec.Offset, rec.Size, last)
		}
		last = rec.Offset
	}
	if c := r.Counts(); n+c.Skipped() != len(good) || c.RobotFrames+c.SentFrames+c.Qualities+c.BridgeLinkCounts+c.Events != n {
		t.Fatalf("%d returned, counts %+v, %d good framings", n, c, len(good))
	}
	if r.End() == EndCutOff {
		undecided(r.CutOff())
	}
	switch {
	case stop == len(data) && logEnd:
		if r.End() != EndClean {
			t.Fatalf("%s, want ended cleanly", r.End())
		}
	default:
		if r.End() != EndCutOff || r.CutOff() != int64(stop) {
			t.Fatalf("%s at %d, want cut off at %d", r.End(), r.CutOff(), stop)
		}
	}
}

func FuzzReader(f *testing.F) {
	for _, s := range readerSeeds(f) {
		f.Add(s)
	}
	f.Fuzz(func(t *testing.T, data []byte) {
		checkReader(t, data, false)
		checkReader(t, data, true)
	})
}

// countingReader counts the bytes read from it.
type countingReader struct {
	r io.Reader
	n int64
}

func (c *countingReader) Read(p []byte) (int, error) {
	n, err := c.r.Read(p)
	c.n += int64(n)
	return n, err
}
