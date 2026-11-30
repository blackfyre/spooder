// Package settings is the handheld's settings screen without SDL (openspec
// change handheld-session-log, design D6): its rows, the selection, the
// logging and sound toggles kept at once, the handheld's logs by count and
// size, and deleting them behind a confirmation. cmd/spooder-handheld draws
// it and feeds it presses.
package settings

import (
	"errors"
	"fmt"
	"io/fs"
	"os"
	"path/filepath"
	"time"

	"github.com/blackfyre/spooder/desktop/handheld/internal/recorder"
)

// Toggle is a setting kept between runs: recorder.Setting (logging) and
// feedback.Setting (the sound) are both one.
type Toggle interface {
	On() bool
	Save(on bool) error
}

// Row is one row of the settings screen.
type Row int

const (
	// Logging switches the session log on and off.
	Logging Row = iota
	// Sound switches the sound feedback on and off (the choice Select + B
	// switches while driving).
	Sound
	// DeleteLogs shows the handheld's logs by count and size and deletes
	// them.
	DeleteLogs
	rowCount
)

func (r Row) String() string {
	switch r {
	case Logging:
		return "logging"
	case Sound:
		return "sound"
	case DeleteLogs:
		return "delete logs"
	}
	return fmt.Sprintf("Row(%d)", int(r))
}

// Confirm is the delete confirmation's state.
type Confirm int

const (
	// Idle: no delete asked for.
	Idle Confirm = iota
	// Asking: A was pressed on DeleteLogs; a second A within ConfirmWindow
	// deletes, B or the window running out cancels.
	Asking
)

func (c Confirm) String() string {
	switch c {
	case Idle:
		return "idle"
	case Asking:
		return "asking"
	}
	return fmt.Sprintf("Confirm(%d)", int(c))
}

// ConfirmWindow is how long the delete waits for its second press of A.
const ConfirmWindow = 3 * time.Second

// Logs is the handheld's logs in the log folder.
type Logs struct {
	Count int
	Bytes int64
}

// Model is the settings screen. It is used from one goroutine.
type Model struct {
	logging, sound     Toggle
	dir                string // the log folder, "" for none
	sel                Row
	loggingOn, soundOn bool
	logs               Logs
	confirm            Confirm
	askedAt            time.Time // Asking: the first press of A
	notice             string    // the last problem worth showing, or ""
}

// New opens the settings screen on the kept toggles and the handheld's logs
// in dir ("" when there is no log folder: off the device without
// --log-dir).
func New(logging, sound Toggle, dir string) *Model {
	m := &Model{logging: logging, sound: sound, dir: dir}
	m.loggingOn, m.soundOn = logging.On(), sound.On()
	m.scan()
	return m
}

// setConfirm is the only writer of the confirmation's state.
func (m *Model) setConfirm(to Confirm, now time.Time) {
	m.confirm = to
	if to == Asking {
		m.askedAt = now
	}
}

// expire cancels a confirmation whose window has run out.
func (m *Model) expire(now time.Time) {
	if m.confirm == Asking && now.Sub(m.askedAt) >= ConfirmWindow {
		m.setConfirm(Idle, now)
	}
}

// Tick runs out a pending delete's window; call it every redraw.
func (m *Model) Tick(now time.Time) { m.expire(now) }

// Up moves the selection up, cancelling a pending delete.
func (m *Model) Up(now time.Time) {
	m.setConfirm(Idle, now)
	if m.sel > 0 {
		m.sel--
	}
}

// Down moves the selection down, cancelling a pending delete.
func (m *Model) Down(now time.Time) {
	m.setConfirm(Idle, now)
	if m.sel < rowCount-1 {
		m.sel++
	}
}

// A switches the selected setting, kept at once, or on DeleteLogs asks for
// the delete and, pressed again within ConfirmWindow, deletes.
func (m *Model) A(now time.Time) {
	m.expire(now)
	switch m.sel {
	case Logging:
		m.loggingOn = m.flip(m.logging, m.loggingOn, "logging")
	case Sound:
		m.soundOn = m.flip(m.sound, m.soundOn, "sound")
	case DeleteLogs:
		switch {
		case m.confirm == Asking:
			m.setConfirm(Idle, now)
			m.delete()
		case m.dir != "" && m.logs.Count > 0:
			m.setConfirm(Asking, now)
		}
	}
}

// flip saves the opposite of on in t and returns what t now holds.
func (m *Model) flip(t Toggle, on bool, what string) bool {
	m.notice = ""
	if err := t.Save(!on); err != nil {
		m.notice = what + " setting: " + err.Error()
	}
	return t.On()
}

// B cancels a pending delete, leaving the screen shown (false), or asks to
// return to the start screen (true).
func (m *Model) B(now time.Time) bool {
	m.expire(now)
	if m.confirm == Asking {
		m.setConfirm(Idle, now)
		return false
	}
	return true
}

// Selected is the selected row.
func (m *Model) Selected() Row { return m.sel }

// LoggingOn is the kept logging setting.
func (m *Model) LoggingOn() bool { return m.loggingOn }

// SoundOn is the kept sound setting.
func (m *Model) SoundOn() bool { return m.soundOn }

// Logs is the handheld's logs as last counted.
func (m *Model) Logs() Logs { return m.logs }

// Dir is the log folder, "" for none.
func (m *Model) Dir() string { return m.dir }

// Confirm is the delete confirmation's state at now.
func (m *Model) Confirm(now time.Time) Confirm {
	m.expire(now)
	return m.confirm
}

// Notice is the last problem worth showing (a setting not kept, a log not
// deleted), or "".
func (m *Model) Notice() string { return m.notice }

// logFiles is the handheld's logs in the folder: regular files named
// handheld-NNNNNN.splog in any case. A missing folder holds none.
func (m *Model) logFiles() ([]fs.FileInfo, error) {
	if m.dir == "" {
		return nil, nil
	}
	entries, err := os.ReadDir(m.dir)
	if errors.Is(err, fs.ErrNotExist) {
		return nil, nil
	}
	var logs []fs.FileInfo
	for _, e := range entries {
		if _, ok := recorder.ParseLogName(e.Name()); !ok || !e.Type().IsRegular() {
			continue
		}
		info, ierr := e.Info()
		if ierr != nil {
			continue // removed meanwhile
		}
		logs = append(logs, info)
	}
	return logs, err
}

// scan counts the handheld's logs.
func (m *Model) scan() {
	files, err := m.logFiles()
	m.logs = Logs{}
	for _, f := range files {
		m.logs.Count++
		m.logs.Bytes += f.Size()
	}
	if err != nil {
		m.notice = "log folder: " + err.Error()
	}
}

// delete removes the handheld's logs, nothing else in the folder, then
// counts what is left.
func (m *Model) delete() {
	m.notice = ""
	files, err := m.logFiles()
	var failed int
	var first error
	for _, f := range files {
		if rerr := os.Remove(filepath.Join(m.dir, f.Name())); rerr != nil && !errors.Is(rerr, fs.ErrNotExist) {
			failed++
			if first == nil {
				first = rerr
			}
		}
	}
	m.scan()
	switch {
	case failed > 0:
		m.notice = fmt.Sprintf("%d not deleted: %v", failed, first)
	case err != nil:
		m.notice = "log folder: " + err.Error()
	}
}

// LogsText is the logs' count and total size, as the screen shows them.
func LogsText(l Logs) string {
	switch l.Count {
	case 0:
		return "No logs"
	case 1:
		return "1 log · " + Size(l.Bytes)
	}
	return fmt.Sprintf("%d logs · %s", l.Count, Size(l.Bytes))
}

// Size is a size in bytes, in decimal units (B, kB, MB, GB).
func Size(b int64) string {
	const unit = 1000
	if b < unit {
		return fmt.Sprintf("%d B", b)
	}
	v, suffix := float64(b), ""
	for _, s := range []string{"kB", "MB", "GB", "TB"} {
		v /= unit
		suffix = s
		if v < unit-0.5 { // else it would read as 1000
			break
		}
	}
	if v < 10 {
		return fmt.Sprintf("%.1f %s", v, suffix)
	}
	return fmt.Sprintf("%.0f %s", v, suffix)
}
