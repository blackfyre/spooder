// Package recorder is the handheld's session log recorder (openspec change
// handheld-session-log, designs D3, D3a and D5): it owns one log file on the
// SD card (or in a directory given on the command line), takes records from
// the link's tap, the app and the drive loop through a bounded queue that
// never blocks, and writes them from its own goroutine through a 64 KiB
// buffer, flushed and synced every 2 s, in the session-log format
// (desktop/internal/sessionlog).
package recorder

import (
	"bufio"
	"errors"
	"fmt"
	"path/filepath"
	"runtime/debug"
	"strings"
	"sync"
	"time"

	"github.com/blackfyre/spooder/desktop/internal/protocol"
	"github.com/blackfyre/spooder/desktop/internal/sessionlog"
)

const (
	// QueueSize is the records the queue holds, about 8 s of a run at 125
	// records a second (design D3).
	QueueSize = 1024
	// BufferSize is the write buffer in front of the file.
	BufferSize = 64 << 10
	// SyncPeriod is how often the buffer is flushed and the file synced.
	SyncPeriod = 2 * time.Second
	// Bound is the longest Sync and Close wait for the card (design D3a).
	Bound = time.Second
)

// ErrTimedOut is Sync's or Close's error when the card has not completed
// within Bound.
var ErrTimedOut = errors.New("session log: the card did not complete within 1 s")

// State is the recorder's state.
type State int

const (
	// Opening: the log's start is taken and records are queued; the
	// writer makes the file.
	Opening State = iota
	// Recording: the file is open and records are written (Status.Name).
	Recording
	// Stopped: a problem stopped logging or kept it from starting
	// (Status.Reason); records are dropped.
	Stopped
	// Closed: Close was called; records are dropped.
	Closed
)

func (s State) String() string {
	switch s {
	case Opening:
		return "opening"
	case Recording:
		return "recording"
	case Stopped:
		return "stopped"
	case Closed:
		return "closed"
	}
	return fmt.Sprintf("State(%d)", int(s))
}

// accepting tells the states that queue records.
func (s State) accepting() bool { return s == Opening || s == Recording }

// Status is what the drive screen shows of the recorder.
type Status struct {
	State  State
	Name   string // Recording (and Closed after it): the log's file name
	Reason string // Stopped: why
}

// Options open a recorder.
type Options struct {
	Dir      string // the log folder, made when missing
	FS       FS     // nil: OSFS
	Clock    Clock  // nil: RealClock
	Identity string // the build identity for the header; "" for none
}

// record is one record handed over, its bytes copied.
type record struct {
	kind    sessionlog.Kind
	at      time.Time
	n       int
	frame   [protocol.MaxFrameSize]byte
	quality sessionlog.Quality
	event   sessionlog.Event
}

// Recorder is one run's log. Its methods are safe for concurrent use, and
// a nil *Recorder takes every call and does nothing (logging off).
type Recorder struct {
	dir      string
	fs       FS
	clock    Clock
	identity string
	start    time.Time

	q       chan record
	syncs   chan chan struct{}
	closing chan struct{} // closed by Close
	exited  chan struct{} // closed when the writer goroutine ends

	mu      sync.Mutex
	status  Status
	dropped uint32 // records dropped since the last records dropped event
}

// Open takes the log's start now, before any record can be stamped, and
// starts the writer goroutine, which makes the folder and the file, writes
// the header and then the records. Nothing here waits for the card.
func Open(o Options) *Recorder {
	if o.FS == nil {
		o.FS = OSFS{}
	}
	if o.Clock == nil {
		o.Clock = RealClock{}
	}
	if len(o.Identity) > sessionlog.MaxIdentity || !printableASCII(o.Identity) {
		o.Identity = ""
	}
	r := &Recorder{
		dir: o.Dir, fs: o.FS, clock: o.Clock, identity: o.Identity,
		start:   o.Clock.Now(),
		q:       make(chan record, QueueSize),
		syncs:   make(chan chan struct{}),
		closing: make(chan struct{}),
		exited:  make(chan struct{}),
		status:  Status{State: Opening},
	}
	go r.run()
	return r
}

// Start is the log's start: the origin of every record's time.
func (r *Recorder) Start() time.Time { return r.start }

// Status is the recorder's state, the log's name and the reason it
// stopped.
func (r *Recorder) Status() Status {
	if r == nil {
		return Status{State: Closed}
	}
	r.mu.Lock()
	defer r.mu.Unlock()
	return r.status
}

// transition is the only writer of the state; it holds the guards: Closed
// is final, Stopped leads only to Closed, Recording only from Opening.
func (r *Recorder) transition(to State, name, reason string) bool {
	r.mu.Lock()
	defer r.mu.Unlock()
	from := r.status.State
	switch {
	case from == Closed:
		return false
	case from == Stopped && to != Closed:
		return false
	case to == Recording && from != Opening:
		return false
	case to == Opening:
		return false
	}
	switch to {
	case Recording:
		r.status = Status{State: Recording, Name: name}
	case Stopped:
		r.status = Status{State: Stopped, Name: r.status.Name, Reason: reason}
	case Closed:
		r.status.State = Closed
	}
	return true
}

// put queues rec without blocking: when the queue is full it is dropped
// and counted, and the next record that finds room is preceded by a
// records dropped event with the count. Only put adds to the queue, under
// the lock, so room seen here does not shrink before the sends.
func (r *Recorder) put(rec *record) {
	r.mu.Lock()
	defer r.mu.Unlock()
	if !r.status.State.accepting() {
		return
	}
	if r.dropped > 0 {
		if cap(r.q)-len(r.q) < 2 {
			r.dropped++ // no room for the event and the record together
			return
		}
		r.q <- record{kind: sessionlog.KindEvent, at: rec.at, event: sessionlog.Event{Code: sessionlog.EventRecordsDropped, Count: r.dropped}}
		r.q <- *rec
		r.dropped = 0
		return
	}
	select {
	case r.q <- *rec:
	default:
		r.dropped++
	}
}

// frame queues a frame record, its bytes copied.
func (r *Recorder) frame(kind sessionlog.Kind, b []byte, at time.Time) {
	if r == nil || len(b) > protocol.MaxFrameSize {
		return
	}
	rec := record{kind: kind, at: at, n: len(b)}
	copy(rec.frame[:], b)
	r.put(&rec)
}

// RobotFrame queues a robot frame as received at at (udplink.Tap).
func (r *Recorder) RobotFrame(b []byte, at time.Time) { r.frame(sessionlog.KindRobotFrame, b, at) }

// SentFrame queues a frame as sent at at (udplink.Tap).
func (r *Recorder) SentFrame(b []byte, at time.Time) { r.frame(sessionlog.KindSentFrame, b, at) }

// Quality queues a link quality record taken at at.
func (r *Recorder) Quality(q sessionlog.Quality, at time.Time) {
	if r == nil {
		return
	}
	r.put(&record{kind: sessionlog.KindQuality, at: at, quality: q})
}

// Event queues an event that happened at at.
func (r *Recorder) Event(e sessionlog.Event, at time.Time) {
	if r == nil {
		return
	}
	r.put(&record{kind: sessionlog.KindEvent, at: at, event: e})
}

// Sync asks the writer to flush and fsync everything queued so far and
// waits for it at most Bound; ErrTimedOut when it has not completed
// (design D3a: the caller goes on, and the writer completes the sync
// whenever the card lets it). A stopped or closed recorder returns at once.
func (r *Recorder) Sync() error {
	if r == nil || !r.Status().State.accepting() {
		return nil
	}
	timer := time.NewTimer(Bound)
	defer timer.Stop()
	done := make(chan struct{})
	select {
	case r.syncs <- done:
	case <-r.exited:
		return nil
	case <-timer.C:
		return ErrTimedOut
	}
	select {
	case <-done:
		return nil
	case <-r.exited:
		return nil
	case <-timer.C:
		return ErrTimedOut
	}
}

// Close stops taking records, and has the writer write those queued, a
// records dropped event for drops no later record carried, and the log end
// event, flush, fsync and close the file, waiting for it at
// most Bound: ErrTimedOut when it has not completed, the writer abandoned
// (the log may then end without the log end event). Records handed over
// after Close are dropped, and a second Close returns at once.
func (r *Recorder) Close() error {
	if r == nil {
		return nil
	}
	r.mu.Lock()
	from := r.status.State
	r.mu.Unlock()
	if !r.transition(Closed, "", "") {
		return nil // closed already
	}
	if from == Stopped {
		return nil // the writer has stopped by itself
	}
	close(r.closing)
	timer := time.NewTimer(Bound)
	defer timer.Stop()
	select {
	case <-r.exited:
		return nil
	case <-timer.C:
		return ErrTimedOut
	}
}

// writer is the goroutine's open log.
type writer struct {
	f     File
	buf   *bufio.Writer
	log   *sessionlog.Writer
	dirty bool // bytes written since the last sync
}

// run is the writer goroutine.
func (r *Recorder) run() {
	defer close(r.exited)
	w, err := r.open()
	if err != nil {
		r.transition(Stopped, "", err.Error())
		return
	}
	tick, stop := r.clock.NewTicker(SyncPeriod)
	defer stop()
	for {
		select {
		case rec := <-r.q:
			err = r.write(w, &rec)
		case <-tick:
			err = w.sync()
		case done := <-r.syncs:
			// Everything queued before the request, then the sync.
			for n := len(r.q); n > 0 && err == nil; n-- {
				rec := <-r.q
				err = r.write(w, &rec)
			}
			if err == nil {
				err = w.sync()
			}
			close(done)
		case <-r.closing:
			// Nothing is queued after Close: write what is left, the log
			// end, then flush, sync and close.
			for n := len(r.q); n > 0 && err == nil; n-- {
				rec := <-r.q
				err = r.write(w, &rec)
			}
			// Records dropped with no later record to carry the count are
			// counted before the log end (put takes none after Close).
			r.mu.Lock()
			dropped := r.dropped
			r.dropped = 0
			r.mu.Unlock()
			now := sessionlog.Millis(r.start, r.clock.Now())
			if err == nil && dropped > 0 {
				w.dirty = true
				err = w.log.Event(now, sessionlog.Event{Code: sessionlog.EventRecordsDropped, Count: dropped})
			}
			if err == nil {
				w.dirty = true
				err = w.log.Event(now, sessionlog.Event{Code: sessionlog.EventLogEnd})
			}
			if err == nil {
				err = w.sync()
			}
			if cerr := w.f.Close(); err == nil {
				err = cerr
			}
			if err != nil {
				r.transition(Stopped, "", stopReason("write", err))
			}
			return
		}
		if err != nil {
			r.transition(Stopped, "", stopReason("write", err))
			_ = w.f.Close()
			return
		}
	}
}

// openError is a reason the log did not start.
type openError string

func (e openError) Error() string { return string(e) }

// open makes the folder, checks the free space, takes the next session
// counter, creates the file with O_EXCL (the next counter when the name is
// taken, up to createTries), keeps the counter, syncs the folder, and
// writes and syncs the header (design D5).
func (r *Recorder) open() (*writer, error) {
	if err := r.fs.MkdirAll(r.dir); err != nil {
		return nil, openError(stopReason("log folder", err))
	}
	if free, err := r.fs.Free(r.dir); err == nil && free < MinFree {
		return nil, openError(fmt.Sprintf("card has less than %d MB free", MinFree>>20))
	}
	names, err := r.fs.ReadDir(r.dir)
	if err != nil {
		return nil, openError(stopReason("log folder", err))
	}
	n := nextCounter(readCounter(r.fs, r.dir), names)
	var f File
	var name string
	for try := 0; ; try++ {
		if try == createTries {
			return nil, openError(fmt.Sprintf("%d log names taken", createTries))
		}
		if n > MaxCounter {
			return nil, openError("log numbers used up")
		}
		name = LogName(n)
		f, err = r.fs.Create(filepath.Join(r.dir, name), true)
		if err == nil {
			break
		}
		if !errors.Is(err, errExist) {
			return nil, openError(stopReason("create", err))
		}
		n++
	}
	// A lost counter cannot reuse a number still on the card (the names
	// count too), so a counter that cannot be kept does not stop the log.
	_ = writeCounter(r.fs, r.dir, n)
	if err := r.fs.SyncDir(r.dir); err != nil {
		_ = f.Close()
		return nil, openError(stopReason("log folder", err))
	}
	wall, known := WallClock(r.start)
	buf := bufio.NewWriterSize(f, BufferSize)
	log, err := sessionlog.NewWriter(buf, sessionlog.Header{
		Writer:          sessionlog.WriterHandheld,
		ProtocolVersion: protocol.Version,
		Counter:         n,
		WallClockKnown:  known,
		WallClockMs:     wall,
		Identity:        r.identity,
	})
	w := &writer{f: f, buf: buf, log: log, dirty: true}
	if err == nil {
		err = w.sync() // the header durable, so the log reads from the start
	}
	if err != nil {
		_ = f.Close()
		return nil, openError(stopReason("write", err))
	}
	r.transition(Recording, name, "")
	return w, nil
}

// write writes one record, its time from the log's start.
func (r *Recorder) write(w *writer, rec *record) error {
	ms := sessionlog.Millis(r.start, rec.at)
	w.dirty = true
	switch rec.kind {
	case sessionlog.KindRobotFrame:
		return w.log.RobotFrame(ms, rec.frame[:rec.n])
	case sessionlog.KindSentFrame:
		return w.log.SentFrame(ms, rec.frame[:rec.n])
	case sessionlog.KindQuality:
		return w.log.Quality(ms, rec.quality)
	case sessionlog.KindEvent:
		return w.log.Event(ms, rec.event)
	}
	return nil
}

// sync flushes the buffer and fsyncs the file when anything was written
// since the last sync.
func (w *writer) sync() error {
	if !w.dirty {
		return nil
	}
	if err := w.buf.Flush(); err != nil {
		return err
	}
	if err := w.f.Sync(); err != nil {
		return err
	}
	w.dirty = false
	return nil
}

func printableASCII(s string) bool {
	for i := 0; i < len(s); i++ {
		if s[i] < 0x20 || s[i] > 0x7E {
			return false
		}
	}
	return true
}

// BuildIdentity is the binary's VCS revision (12 hex digits, "-dirty" when
// modified) from its build information, or "" when the build has none
// (the device build sets -buildvcs=false).
func BuildIdentity() string {
	bi, ok := debug.ReadBuildInfo()
	if !ok {
		return ""
	}
	var rev, modified string
	for _, s := range bi.Settings {
		switch s.Key {
		case "vcs.revision":
			rev = s.Value
		case "vcs.modified":
			modified = s.Value
		}
	}
	if len(rev) > 12 {
		rev = rev[:12]
	}
	if rev != "" && modified == "true" {
		rev += "-dirty"
	}
	return strings.TrimSpace(rev)
}
