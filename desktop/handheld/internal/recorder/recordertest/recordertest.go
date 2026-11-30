// Package recordertest is a fake file system and clock for the recorder's
// tests and the app's: an in-memory card whose creates, writes and syncs
// can be made to fail or to block, and a clock the test advances.
package recordertest

import (
	"fmt"
	"io/fs"
	"path/filepath"
	"sort"
	"sync"
	"time"

	"github.com/blackfyre/spooder/desktop/handheld/internal/recorder"
)

// FS is an in-memory recorder.FS. Its zero value is not usable: use NewFS.
type FS struct {
	mu      sync.Mutex
	dirs    map[string]bool
	files   map[string]*file
	ops     []string
	free    uint64
	freeErr error
	// createHook, if set, runs before each create; a non-nil error fails it.
	createHook func(name string, exclusive bool) error
	writeDelay time.Duration
	syncDelay  time.Duration
	writeErr   error
	release    chan struct{}
	released   sync.Once
}

type file struct {
	data   []byte
	synced []byte
	writes []int
	closed bool
}

// NewFS returns an empty card with plenty of free space.
func NewFS() *FS {
	return &FS{dirs: map[string]bool{"/": true}, files: map[string]*file{}, free: 1 << 40, release: make(chan struct{})}
}

func (f *FS) op(format string, args ...any) {
	f.ops = append(f.ops, fmt.Sprintf(format, args...))
}

// Ops is every operation done, in order: "mkdir D", "create P excl",
// "create P", "write P N", "sync P", "close P", "rename A B", "syncdir D".
func (f *FS) Ops() []string {
	f.mu.Lock()
	defer f.mu.Unlock()
	return append([]string(nil), f.ops...)
}

// SetFree sets the free bytes the card reports, or err for not known.
func (f *FS) SetFree(n uint64, err error) {
	f.mu.Lock()
	f.free, f.freeErr = n, err
	f.mu.Unlock()
}

// SetCreateHook sets a hook run before each create.
func (f *FS) SetCreateHook(h func(name string, exclusive bool) error) {
	f.mu.Lock()
	f.createHook = h
	f.mu.Unlock()
}

// SetWriteDelay makes every later write block for d, or until Release.
func (f *FS) SetWriteDelay(d time.Duration) {
	f.mu.Lock()
	f.writeDelay = d
	f.mu.Unlock()
}

// SetSyncDelay makes every later file sync block for d, or until Release.
func (f *FS) SetSyncDelay(d time.Duration) {
	f.mu.Lock()
	f.syncDelay = d
	f.mu.Unlock()
}

// SetWriteErr makes every later write fail with err (nil: succeed).
func (f *FS) SetWriteErr(err error) {
	f.mu.Lock()
	f.writeErr = err
	f.mu.Unlock()
}

// Release ends every block, now and later; calling it again does nothing.
func (f *FS) Release() { f.released.Do(func() { close(f.release) }) }

func (f *FS) block(d time.Duration) {
	if d <= 0 {
		return
	}
	t := time.NewTimer(d)
	defer t.Stop()
	select {
	case <-t.C:
	case <-f.release:
	}
}

// AddFile puts a file on the card, making its folder.
func (f *FS) AddFile(name string, data []byte) {
	f.mu.Lock()
	defer f.mu.Unlock()
	name = filepath.Clean(name)
	f.mkdirs(filepath.Dir(name))
	f.files[name] = &file{data: append([]byte(nil), data...), synced: append([]byte(nil), data...)}
}

// Data is a file's bytes as written, nil when it does not exist.
func (f *FS) Data(name string) []byte {
	f.mu.Lock()
	defer f.mu.Unlock()
	if x, ok := f.files[filepath.Clean(name)]; ok {
		return append([]byte{}, x.data...)
	}
	return nil
}

// Synced is a file's bytes as the last completed sync left them: what a
// power loss would keep.
func (f *FS) Synced(name string) []byte {
	f.mu.Lock()
	defer f.mu.Unlock()
	if x, ok := f.files[filepath.Clean(name)]; ok {
		return append([]byte{}, x.synced...)
	}
	return nil
}

// Writes is the size of each write to a file, in order.
func (f *FS) Writes(name string) []int {
	f.mu.Lock()
	defer f.mu.Unlock()
	if x, ok := f.files[filepath.Clean(name)]; ok {
		return append([]int(nil), x.writes...)
	}
	return nil
}

// Names is the sorted names of the files in dir.
func (f *FS) Names(dir string) []string {
	f.mu.Lock()
	defer f.mu.Unlock()
	return f.names(filepath.Clean(dir))
}

func (f *FS) names(dir string) []string {
	var out []string
	for p := range f.files {
		if filepath.Dir(p) == dir {
			out = append(out, filepath.Base(p))
		}
	}
	sort.Strings(out)
	return out
}

func (f *FS) mkdirs(dir string) {
	for d := dir; !f.dirs[d]; d = filepath.Dir(d) {
		f.dirs[d] = true
	}
}

// MkdirAll makes dir and its parents.
func (f *FS) MkdirAll(dir string) error {
	f.mu.Lock()
	defer f.mu.Unlock()
	dir = filepath.Clean(dir)
	f.op("mkdir %s", dir)
	f.mkdirs(dir)
	return nil
}

// ReadDir returns the names in dir.
func (f *FS) ReadDir(dir string) ([]string, error) {
	f.mu.Lock()
	defer f.mu.Unlock()
	dir = filepath.Clean(dir)
	if !f.dirs[dir] {
		return nil, fs.ErrNotExist
	}
	return f.names(dir), nil
}

// ReadFile reads a file whole.
func (f *FS) ReadFile(name string) ([]byte, error) {
	f.mu.Lock()
	defer f.mu.Unlock()
	x, ok := f.files[filepath.Clean(name)]
	if !ok {
		return nil, fs.ErrNotExist
	}
	return append([]byte(nil), x.data...), nil
}

// Create creates name, failing with fs.ErrExist when exclusive and taken.
func (f *FS) Create(name string, exclusive bool) (recorder.File, error) {
	f.mu.Lock()
	hook := f.createHook
	f.mu.Unlock()
	name = filepath.Clean(name)
	if hook != nil {
		if err := hook(name, exclusive); err != nil {
			return nil, err
		}
	}
	f.mu.Lock()
	defer f.mu.Unlock()
	if exclusive {
		f.op("create %s excl", name)
	} else {
		f.op("create %s", name)
	}
	if !f.dirs[filepath.Dir(name)] {
		return nil, fs.ErrNotExist
	}
	if _, ok := f.files[name]; ok && exclusive {
		return nil, &fs.PathError{Op: "open", Path: name, Err: fs.ErrExist}
	}
	x := &file{}
	f.files[name] = x
	return &handle{fs: f, name: name, f: x}, nil
}

// Rename moves from to to, replacing to.
func (f *FS) Rename(from, to string) error {
	f.mu.Lock()
	defer f.mu.Unlock()
	from, to = filepath.Clean(from), filepath.Clean(to)
	f.op("rename %s %s", from, to)
	x, ok := f.files[from]
	if !ok {
		return fs.ErrNotExist
	}
	delete(f.files, from)
	f.files[to] = x
	return nil
}

// SyncDir records the folder's sync.
func (f *FS) SyncDir(dir string) error {
	f.mu.Lock()
	defer f.mu.Unlock()
	f.op("syncdir %s", filepath.Clean(dir))
	return nil
}

// Free is the free bytes set by SetFree.
func (f *FS) Free(string) (uint64, error) {
	f.mu.Lock()
	defer f.mu.Unlock()
	return f.free, f.freeErr
}

type handle struct {
	fs   *FS
	name string
	f    *file
}

func (h *handle) Write(b []byte) (int, error) {
	h.fs.mu.Lock()
	d, werr := h.fs.writeDelay, h.fs.writeErr
	h.fs.mu.Unlock()
	h.fs.block(d)
	h.fs.mu.Lock()
	defer h.fs.mu.Unlock()
	if werr != nil {
		return 0, werr
	}
	if h.f.closed {
		return 0, fs.ErrClosed
	}
	h.fs.op("write %s %d", h.name, len(b))
	h.f.data = append(h.f.data, b...)
	h.f.writes = append(h.f.writes, len(b))
	return len(b), nil
}

// Sync keeps the bytes written before it was called once its delay ends.
func (h *handle) Sync() error {
	h.fs.mu.Lock()
	d := h.fs.syncDelay
	n := len(h.f.data)
	h.fs.mu.Unlock()
	h.fs.block(d)
	h.fs.mu.Lock()
	defer h.fs.mu.Unlock()
	h.fs.op("sync %s", h.name)
	h.f.synced = append([]byte(nil), h.f.data[:n]...)
	return nil
}

func (h *handle) Close() error {
	h.fs.mu.Lock()
	defer h.fs.mu.Unlock()
	h.fs.op("close %s", h.name)
	h.f.closed = true
	return nil
}

// Clock is a recorder.Clock the test advances.
type Clock struct {
	mu      sync.Mutex
	now     time.Time
	tickers []*ticker
}

type ticker struct {
	period time.Duration
	next   time.Time
	c      chan time.Time
	gone   bool
}

// NewClock returns a clock at now.
func NewClock(now time.Time) *Clock { return &Clock{now: now} }

// Now is the clock's time.
func (c *Clock) Now() time.Time {
	c.mu.Lock()
	defer c.mu.Unlock()
	return c.now
}

// NewTicker ticks every d of advanced time.
func (c *Clock) NewTicker(d time.Duration) (<-chan time.Time, func()) {
	c.mu.Lock()
	defer c.mu.Unlock()
	t := &ticker{period: d, next: c.now.Add(d), c: make(chan time.Time, 1)}
	c.tickers = append(c.tickers, t)
	return t.c, func() {
		c.mu.Lock()
		t.gone = true
		c.mu.Unlock()
	}
}

// Tickers is the tickers made and not stopped.
func (c *Clock) Tickers() int {
	c.mu.Lock()
	defer c.mu.Unlock()
	n := 0
	for _, t := range c.tickers {
		if !t.gone {
			n++
		}
	}
	return n
}

// Advance moves the clock by d, ticking each ticker that falls due (a tick
// not taken yet is not doubled, as time.Ticker's).
func (c *Clock) Advance(d time.Duration) {
	c.mu.Lock()
	defer c.mu.Unlock()
	c.now = c.now.Add(d)
	for _, t := range c.tickers {
		for !t.gone && !t.next.After(c.now) {
			select {
			case t.c <- t.next:
			default:
			}
			t.next = t.next.Add(t.period)
		}
	}
}
