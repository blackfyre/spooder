package main

import (
	"time"

	"github.com/veandco/go-sdl2/sdl"

	"github.com/blackfyre/spooder/desktop/handheld/internal/padmap"
	"github.com/blackfyre/spooder/desktop/handheld/internal/settings"
)

// The settings screen (openspec change handheld-session-log, design D6),
// drawn with the start screen's parts: one panel with a row per setting,
// the selected row in a well with an orange edge, the log folder and any
// problem below, and the keys along the bottom.

// settingsRow is one row as drawn.
type settingsRow struct {
	label, value string
	colour       sdl.Color
}

// onOff is a toggle's value.
func onOff(on bool) string {
	if on {
		return "On"
	}
	return "Off"
}

// settingsRows are the rows of m at now.
func settingsRows(m *settings.Model, now time.Time) []settingsRow {
	logs, lc := settings.LogsText(m.Logs()), colText
	switch {
	case m.Dir() == "":
		logs, lc = "No log folder", colMuted
	case m.Confirm(now) == settings.Asking:
		logs, lc = "Press A again to delete "+settings.LogsText(m.Logs()), colAccentTxt
	}
	return []settingsRow{
		{"LOGGING", onOff(m.LoggingOn()), colText},
		{"SOUND", onOff(m.SoundOn()), colText},
		{"DELETE LOGS", logs, lc},
	}
}

// settingsKeys are the settings screen's keys at now: A names what it does
// on the selected row, B cancels while a delete asks.
func settingsKeys(m *settings.Model, now time.Time) []footKey {
	a, b := "SWITCH", "BACK"
	if m.Selected() == settings.DeleteLogs {
		a = "DELETE"
		if m.Confirm(now) == settings.Asking {
			a, b = "CONFIRM", "CANCEL"
		}
	}
	return []footKey{
		{key{"↑↓", padmap.HandUp | padmap.HandDown}, "SELECT"},
		{key{"A", padmap.HandA}, a},
		{key{"B", padmap.HandB}, b},
		{key{"MENU", 0}, "QUIT"},
	}
}

// settingsRowH is one row's height.
func (l layout) settingsRowH() int32 { return 2*l.gap(16) + l.valueH }

// settingsScreen draws the settings screen for m at now, keycaps pressed
// while held.
func (s *screen) settingsScreen(m *settings.Model, now time.Time, held padmap.Buttons) {
	l := s.l
	s.fill(0, 0, l.w, l.h, 0, colWindow)
	s.title()
	x, y, w, h, iw := l.startPanel()
	ty := s.panel(x, y, w, h, "01", "SETTINGS", colMuted)
	ix := x + l.gap(panelPad)
	rh := l.settingsRowH()
	labelW := l.gap(260)
	for i, r := range settingsRows(m, now) {
		ry := ty + int32(i)*(rh+l.gap(8))
		if settings.Row(i) == m.Selected() {
			s.fill(ix, ry, iw, rh, l.gap(wellRadius), colWell)
			s.fill(ix, ry, l.gap(5), rh, 0, colAccent)
		}
		s.tracked(s.f.micro, r.label, ix+l.gap(24), ry+(rh-l.microH)/2, colMuted, trackMicro)
		vx := ix + l.gap(24) + labelW
		s.text(s.f.value, r.value, vx, ry+(rh-l.valueH)/2, ix+iw-vx-l.gap(16), r.colour)
	}
	bottom := y + h - l.gap(panelPad)
	if n := m.Notice(); n != "" {
		ny := bottom - l.microH
		nx := ix + s.tracked(s.f.micro, "NOTICE  ", ix, ny, colWarn, trackMicro)
		s.text(s.f.micro, n, nx, ny, ix+iw-nx, colWarn)
		bottom = ny - l.gap(12)
	}
	if d := m.Dir(); d != "" {
		dy := bottom - l.microH
		dx := ix + s.tracked(s.f.micro, "LOG FOLDER  ", ix, dy, colMuted, trackMicro)
		s.text(s.f.micro, d, dx, dy, ix+iw-dx, colMuted)
	}
	s.startFooter(settingsKeys(m, now), held)
	s.endFrame()
	s.win.Present()
}
