package recorder

import (
	"errors"
	"fmt"
	"io"
	"io/fs"
	"os"
	"path/filepath"
	"strconv"
	"strings"
	"syscall"
)

// File is an open log file or temporary counter file.
type File interface {
	io.Writer
	Sync() error
	Close() error
}

// FS is the file system the recorder writes to: the SD card on the device,
// a directory given on the command line elsewhere, a fake in the tests.
type FS interface {
	MkdirAll(dir string) error
	// ReadDir returns the names in dir.
	ReadDir(dir string) ([]string, error)
	ReadFile(name string) ([]byte, error)
	// Create creates name for writing: with exclusive, failing with an
	// error matching fs.ErrExist when it exists (O_EXCL); without, emptying
	// it.
	Create(name string, exclusive bool) (File, error)
	Rename(from, to string) error
	// SyncDir makes dir's entries durable (fsync of the directory).
	SyncDir(dir string) error
	// Free is the bytes available to an unprivileged writer on dir's file
	// system; an error means it is not known.
	Free(dir string) (uint64, error)
}

// OSFS is the running system's file system.
type OSFS struct{}

// MkdirAll makes dir and its parents.
func (OSFS) MkdirAll(dir string) error { return os.MkdirAll(dir, 0o755) }

// ReadDir returns the names in dir.
func (OSFS) ReadDir(dir string) ([]string, error) {
	entries, err := os.ReadDir(dir)
	names := make([]string, 0, len(entries))
	for _, e := range entries {
		names = append(names, e.Name())
	}
	return names, err
}

// ReadFile reads name whole.
func (OSFS) ReadFile(name string) ([]byte, error) { return os.ReadFile(name) }

// Create opens name for writing, with O_EXCL when exclusive.
func (OSFS) Create(name string, exclusive bool) (File, error) {
	flag := os.O_WRONLY | os.O_CREATE
	if exclusive {
		flag |= os.O_EXCL
	} else {
		flag |= os.O_TRUNC
	}
	return os.OpenFile(name, flag, 0o644)
}

// Rename renames from to to, replacing to.
func (OSFS) Rename(from, to string) error { return os.Rename(from, to) }

// SyncDir fsyncs the directory dir.
func (OSFS) SyncDir(dir string) error {
	d, err := os.Open(dir)
	if err != nil {
		return err
	}
	err = d.Sync()
	if cerr := d.Close(); err == nil {
		err = cerr
	}
	return err
}

// Free is the bytes available on dir's file system (statfs).
func (OSFS) Free(dir string) (uint64, error) { return freeBytes(dir) }

// The log's folder below the card's root, and the card's root when
// SDCARD_PATH is not set (design D5).
const (
	logsBelowRoot = "Spooder/logs"
	DefaultCard   = "/mnt/SDCARD"
)

// DeviceDir is the log folder on the device: Spooder/logs at the card's
// root, $SDCARD_PATH when set, else /mnt/SDCARD. getenv may be nil.
func DeviceDir(getenv func(string) string) string {
	root := ""
	if getenv != nil {
		root = getenv("SDCARD_PATH")
	}
	if root == "" {
		root = DefaultCard
	}
	return filepath.Join(root, filepath.FromSlash(logsBelowRoot))
}

// Log names: handheld-NNNNNN.splog, matched without regard to case (the
// card's FAT ignores case).
const (
	namePrefix = "handheld-"
	nameSuffix = ".splog"
	nameDigits = 6
	// MaxCounter is the largest session counter a name holds.
	MaxCounter = 999999
	// CounterFile keeps the session counter in the log folder, as decimal
	// text.
	CounterFile = "counter"
	counterTemp = "counter.tmp"
	// createTries is how many names in a row the recorder tries when a
	// name is taken at the create.
	createTries = 16
)

// LogName is the log file name for counter n.
func LogName(n uint32) string { return fmt.Sprintf("%s%0*d%s", namePrefix, nameDigits, n, nameSuffix) }

// ParseLogName returns the counter of a handheld log's name,
// handheld-NNNNNN.splog in any case, and whether name is one.
func ParseLogName(name string) (uint32, bool) {
	if len(name) != len(namePrefix)+nameDigits+len(nameSuffix) ||
		!strings.EqualFold(name[:len(namePrefix)], namePrefix) ||
		!strings.EqualFold(name[len(name)-len(nameSuffix):], nameSuffix) {
		return 0, false
	}
	digits := name[len(namePrefix) : len(namePrefix)+nameDigits]
	var n uint32
	for i := 0; i < len(digits); i++ {
		c := digits[i]
		if c < '0' || c > '9' {
			return 0, false
		}
		n = n*10 + uint32(c-'0')
	}
	return n, true
}

// readCounter is the kept counter, 0 when missing or unreadable.
func readCounter(fsys FS, dir string) uint32 {
	b, err := fsys.ReadFile(filepath.Join(dir, CounterFile))
	if err != nil {
		return 0
	}
	n, err := strconv.ParseUint(strings.TrimSpace(string(b)), 10, 32)
	if err != nil {
		return 0
	}
	return uint32(n)
}

// nextCounter is one more than the higher of the kept counter and the
// highest handheld log's counter in names (design D5); past MaxCounter
// (a kept counter beyond six digits included) it is MaxCounter + 1, which
// no name holds.
func nextCounter(kept uint32, names []string) uint32 {
	high := min(kept, MaxCounter)
	for _, name := range names {
		if n, ok := ParseLogName(name); ok && n > high {
			high = n
		}
	}
	return high + 1
}

// writeCounter keeps n in dir atomically: a temporary file, synced, then
// renamed over the counter (the caller syncs the directory).
func writeCounter(fsys FS, dir string, n uint32) error {
	tmp := filepath.Join(dir, counterTemp)
	f, err := fsys.Create(tmp, false)
	if err != nil {
		return err
	}
	_, err = f.Write([]byte(strconv.FormatUint(uint64(n), 10) + "\n"))
	if err == nil {
		err = f.Sync()
	}
	if cerr := f.Close(); err == nil {
		err = cerr
	}
	if err != nil {
		return err
	}
	return fsys.Rename(tmp, filepath.Join(dir, CounterFile))
}

// errExist is a create's error for a name taken.
var errExist = fs.ErrExist

// MinFree is the free space on the card below which the recorder does not
// log (design D3).
const MinFree = 64 << 20

// stopReason is a short reason for the drive screen.
func stopReason(what string, err error) string {
	switch {
	case errors.Is(err, syscall.ENOSPC):
		return "card full"
	case errors.Is(err, syscall.EROFS):
		return "card read-only"
	case errors.Is(err, fs.ErrPermission):
		return what + ": permission denied"
	}
	return what + ": " + err.Error()
}

// SettingFile is the file whose presence keeps logging off between runs,
// in the pak's directory beside the binary, as feedback.SettingFile keeps
// the sound (design D5: the rule is copied, not shared).
const SettingFile = "logging-off"

// Setting is the logging toggle kept between runs: off while File exists.
type Setting struct{ File string }

// SettingIn is the setting kept in dir.
func SettingIn(dir string) Setting { return Setting{filepath.Join(dir, SettingFile)} }

// On is whether logging is on: true unless the file exists.
func (s Setting) On() bool {
	_, err := os.Stat(s.File)
	return errors.Is(err, fs.ErrNotExist)
}

// Save keeps on: it removes the file, or creates it empty.
func (s Setting) Save(on bool) error {
	if on {
		if err := os.Remove(s.File); err != nil && !errors.Is(err, fs.ErrNotExist) {
			return err
		}
		return nil
	}
	return os.WriteFile(s.File, nil, 0o644)
}
