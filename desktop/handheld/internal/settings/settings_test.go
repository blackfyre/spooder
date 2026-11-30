package settings

import (
	"errors"
	"os"
	"path/filepath"
	"slices"
	"testing"
	"time"

	"github.com/blackfyre/spooder/desktop/handheld/internal/feedback"
	"github.com/blackfyre/spooder/desktop/handheld/internal/recorder"
)

// rig is a settings screen over a pak folder (the kept toggles) and a log
// folder with files in it.
type rig struct {
	t    *testing.T
	pak  string
	logs string
	m    *Model
	now  time.Time
}

func newRig(t *testing.T, files map[string]int) *rig {
	t.Helper()
	r := &rig{t: t, pak: t.TempDir(), logs: filepath.Join(t.TempDir(), "Spooder", "logs"), now: time.Unix(1000, 0)}
	if err := os.MkdirAll(r.logs, 0o755); err != nil {
		t.Fatal(err)
	}
	for name, size := range files {
		if err := os.WriteFile(filepath.Join(r.logs, name), make([]byte, size), 0o644); err != nil {
			t.Fatal(err)
		}
	}
	r.open()
	return r
}

func (r *rig) open() {
	r.m = New(recorder.SettingIn(r.pak), feedback.SettingIn(r.pak), r.logs)
}

func (r *rig) after(d time.Duration) { r.now = r.now.Add(d) }

func (r *rig) left() []string {
	r.t.Helper()
	entries, err := os.ReadDir(r.logs)
	if err != nil {
		r.t.Fatal(err)
	}
	var names []string
	for _, e := range entries {
		names = append(names, e.Name())
	}
	slices.Sort(names)
	return names
}

func (r *rig) selectRow(row Row) {
	for r.m.Selected() > row {
		r.m.Up(r.now)
	}
	for r.m.Selected() < row {
		r.m.Down(r.now)
	}
}

// The folder of the delete scenarios: three handheld logs (one named in
// upper case), a bridge's log, a note and the kept counter.
func mixedFolder() map[string]int {
	return map[string]int{
		"handheld-000001.splog": 1000,
		"handheld-000002.splog": 2000,
		"HANDHELD-000050.splog": 500,
		"bridge-000412.splog":   7000,
		"notes.txt":             30,
		recorder.CounterFile:    3,
	}
}

func TestSelectionStaysOnTheRows(t *testing.T) {
	r := newRig(t, nil)
	if r.m.Selected() != Logging {
		t.Fatalf("opens on %v, want logging", r.m.Selected())
	}
	r.m.Up(r.now)
	if r.m.Selected() != Logging {
		t.Fatalf("up from the top: %v", r.m.Selected())
	}
	for _, want := range []Row{Sound, DeleteLogs, DeleteLogs} {
		r.m.Down(r.now)
		if r.m.Selected() != want {
			t.Fatalf("down: %v, want %v", r.m.Selected(), want)
		}
	}
}

// Logging is on unless switched off; A switches it, kept at once in the
// pak's folder, so a settings screen opened again (the next run) shows it.
func TestLoggingSwitchedAndKept(t *testing.T) {
	r := newRig(t, nil)
	if !r.m.LoggingOn() {
		t.Fatal("logging off on a fresh install")
	}
	r.m.A(r.now)
	if r.m.LoggingOn() || recorder.SettingIn(r.pak).On() {
		t.Fatalf("logging on after A (shown %v, kept %v)", r.m.LoggingOn(), recorder.SettingIn(r.pak).On())
	}
	if !feedback.SettingIn(r.pak).On() {
		t.Fatal("switching logging switched the sound")
	}
	r.open()
	if r.m.LoggingOn() {
		t.Fatal("logging on when the screen opens again")
	}
	r.m.A(r.now)
	if !r.m.LoggingOn() || !recorder.SettingIn(r.pak).On() {
		t.Fatal("logging not switched on again")
	}
}

// The sound row switches the setting Select + B switches (the sound-off
// file beside the binary).
func TestSoundSwitchedAndKept(t *testing.T) {
	r := newRig(t, nil)
	r.selectRow(Sound)
	r.m.A(r.now)
	if r.m.SoundOn() || feedback.SettingIn(r.pak).On() {
		t.Fatal("sound on after A")
	}
	if !recorder.SettingIn(r.pak).On() {
		t.Fatal("switching the sound switched logging")
	}
	r.open()
	if r.m.SoundOn() {
		t.Fatal("sound on when the screen opens again")
	}
}

// A setting that cannot be kept shows why, and the row shows what is kept.
func TestSettingNotKeptShowsWhy(t *testing.T) {
	r := newRig(t, nil)
	r.m = New(failingToggle{}, feedback.SettingIn(r.pak), r.logs)
	r.m.A(r.now)
	if !r.m.LoggingOn() || r.m.Notice() == "" {
		t.Fatalf("on %v, notice %q", r.m.LoggingOn(), r.m.Notice())
	}
}

type failingToggle struct{}

func (failingToggle) On() bool        { return true }
func (failingToggle) Save(bool) error { return errors.New("read-only") }

// Only handheld-NNNNNN.splog, in any case, is counted and sized.
func TestCountsOnlyHandheldLogs(t *testing.T) {
	r := newRig(t, mixedFolder())
	if got := r.m.Logs(); got != (Logs{Count: 3, Bytes: 3500}) {
		t.Fatalf("logs %+v, want 3 of 3500 bytes", got)
	}
}

func TestDeleteConfirmed(t *testing.T) {
	r := newRig(t, mixedFolder())
	r.selectRow(DeleteLogs)
	r.m.A(r.now)
	if r.m.Confirm(r.now) != Asking {
		t.Fatal("the first A did not ask")
	}
	if len(r.left()) != 6 {
		t.Fatalf("the first A deleted: %v", r.left())
	}
	r.after(ConfirmWindow - time.Millisecond)
	r.m.A(r.now)
	want := []string{"bridge-000412.splog", recorder.CounterFile, "notes.txt"}
	slices.Sort(want)
	if got := r.left(); !slices.Equal(got, want) {
		t.Fatalf("left %v, want %v", got, want)
	}
	if r.m.Logs() != (Logs{}) || r.m.Confirm(r.now) != Idle || r.m.Notice() != "" {
		t.Fatalf("after the delete: logs %+v, %v, notice %q", r.m.Logs(), r.m.Confirm(r.now), r.m.Notice())
	}
}

// 3 s without the second A cancel; the next A asks again.
func TestDeleteTimesOut(t *testing.T) {
	r := newRig(t, mixedFolder())
	r.selectRow(DeleteLogs)
	r.m.A(r.now)
	r.after(ConfirmWindow)
	r.m.Tick(r.now)
	if r.m.Confirm(r.now) != Idle {
		t.Fatal("still asking after 3 s")
	}
	r.m.A(r.now)
	if len(r.left()) != 6 || r.m.Confirm(r.now) != Asking {
		t.Fatalf("A after the timeout: %v, %v", r.left(), r.m.Confirm(r.now))
	}
}

// B while the delete asks only cancels: the settings screen stays.
func TestBCancelsDeleteAndStays(t *testing.T) {
	r := newRig(t, mixedFolder())
	r.selectRow(DeleteLogs)
	r.m.A(r.now)
	if leave := r.m.B(r.now); leave {
		t.Fatal("B during a pending delete left the settings screen")
	}
	if r.m.Confirm(r.now) != Idle {
		t.Fatal("B did not cancel")
	}
	r.m.A(r.now) // asks again: the cancelled first press does not count
	if len(r.left()) != 6 {
		t.Fatalf("deleted after B: %v", r.left())
	}
	r.m.B(r.now)
	if leave := r.m.B(r.now); !leave {
		t.Fatal("B with nothing pending did not leave")
	}
}

// Moving the selection cancels a pending delete.
func TestMoveCancelsDelete(t *testing.T) {
	r := newRig(t, mixedFolder())
	r.selectRow(DeleteLogs)
	r.m.A(r.now)
	r.m.Up(r.now)
	r.m.Down(r.now)
	r.m.A(r.now)
	if len(r.left()) != 6 {
		t.Fatalf("deleted: %v", r.left())
	}
}

// Without logs, or without a log folder, the delete does not ask.
func TestDeleteNeedsLogs(t *testing.T) {
	r := newRig(t, map[string]int{"notes.txt": 1})
	r.selectRow(DeleteLogs)
	r.m.A(r.now)
	if r.m.Confirm(r.now) != Idle {
		t.Fatal("asked with no logs")
	}
	m := New(recorder.SettingIn(r.pak), feedback.SettingIn(r.pak), "")
	m.Down(r.now)
	m.Down(r.now)
	m.A(r.now)
	if m.Confirm(r.now) != Idle || m.Logs() != (Logs{}) {
		t.Fatal("asked with no log folder")
	}
	// A folder not made yet holds no logs and is not a problem.
	m = New(recorder.SettingIn(r.pak), feedback.SettingIn(r.pak), filepath.Join(r.logs, "missing"))
	if m.Logs() != (Logs{}) || m.Notice() != "" {
		t.Fatalf("missing folder: %+v, %q", m.Logs(), m.Notice())
	}
}

func TestLogsText(t *testing.T) {
	for _, c := range []struct {
		l    Logs
		want string
	}{
		{Logs{}, "No logs"},
		{Logs{1, 512}, "1 log · 512 B"},
		{Logs{3, 1_234_567}, "3 logs · 1.2 MB"},
		{Logs{12, 25_000_000}, "12 logs · 25 MB"},
		{Logs{2, 999_999}, "2 logs · 1.0 MB"},
		{Logs{40, 4_200_000_000}, "40 logs · 4.2 GB"},
	} {
		if got := LogsText(c.l); got != c.want {
			t.Errorf("%+v: %q, want %q", c.l, got, c.want)
		}
	}
}
