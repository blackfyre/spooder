package main

import (
	"errors"
	"slices"
	"strings"
	"testing"

	"github.com/veandco/go-sdl2/sdl"

	"github.com/blackfyre/spooder/desktop/handheld/internal/wlan"
)

// wrap keeps every word, in order, on lines no wider than the width.
func TestWrapBreaksAtSpaces(t *testing.T) {
	f := testFonts(t)
	msg := "Join the spooder-drive-XXXX network in NextUI's WiFi settings, with the password shown on the bridge's link page."
	width := textWidth(f.value, "Join the spooder-drive-XXXX network")
	lines := wrap(f.value, msg, width)
	if len(lines) < 3 {
		t.Fatalf("%d lines, want at least 3: %q", len(lines), lines)
	}
	for _, l := range lines {
		if w := textWidth(f.value, l); w > width {
			t.Errorf("line %q is %d wide, the width is %d", l, w, width)
		}
	}
	if got := strings.Join(lines, " "); got != msg {
		t.Errorf("rejoined %q, want %q", got, msg)
	}
	if got := wrap(f.value, "   ", width); len(got) != 0 {
		t.Errorf("blank text wraps to %q", got)
	}
}

// The join message, with the longest network name WiFi allows, fits the
// start screen's panel at the TrimUI's 1280×720 without dropping a line.
func TestJoinMessageFitsTheStartPanel(t *testing.T) {
	f := testFonts(t)
	l := newLayout(1280, 720, f)
	_, _, _, h, iw := l.startPanel()
	msg := (&wlan.NotJoinedError{Network: strings.Repeat("W", 32)}).Error()
	lines := wrap(f.value, msg, iw)
	avail := h - 2*l.gap(panelPad) - l.microH - l.gap(kickerGap)
	if need := int32(len(lines)) * int32(f.value.LineSkip()); need > avail {
		t.Errorf("%d lines need %d, the panel holds %d", len(lines), need, avail)
	}
	for _, line := range lines {
		if textWidth(f.value, line) > iw {
			t.Errorf("line %q wider than the panel", line)
		}
	}
}

func TestFailedPageKicker(t *testing.T) {
	if p := failedPage(&wlan.NotJoinedError{}); p.kicker != "JOIN" || p.checking || !slices.Equal(p.keys, failedKeys) {
		t.Errorf("join message: %+v", p)
	}
	if p := failedPage(errors.New("dial udp: no route")); p.kicker != "START" || p.message != "dial udp: no route" {
		t.Errorf("other error: %+v", p)
	}
	if p := checkingPage(true, ""); !p.checking || p.kicker != "JOIN" || len(p.keys) != 0 {
		t.Errorf("checking on the device: %+v", p)
	}
	if p := readyPage(true, "spooder-drive-1a2b", "192.168.4.1:52040"); p.kicker != "READY" || !strings.Contains(p.message, "spooder-drive-1a2b") || !slices.Equal(p.keys, readyKeys) {
		t.Errorf("ready on the device: %+v", p)
	}
	if p := readyPage(false, "", "127.0.0.1:52040"); !strings.Contains(p.message, "127.0.0.1:52040") {
		t.Errorf("ready off the device: %+v", p)
	}
	// The keycaps: A DRIVE (or RETRY), X SETTINGS, B QUIT.
	var does []string
	for _, k := range readyKeys {
		does = append(does, k.k.label+" "+k.does)
	}
	if got := strings.Join(does, ", "); got != "A DRIVE, X SETTINGS, B QUIT" {
		t.Errorf("ready keys %s", got)
	}
}

// Presses act, releases and repeats do not (design D6); the TrimUI's A is
// SDL's B, its X SDL's Y.
func TestStartEvent(t *testing.T) {
	button := func(typ uint32, b sdl.GameControllerButton) sdl.Event {
		return &sdl.ControllerButtonEvent{Type: typ, Button: uint8(b)}
	}
	key := func(sym sdl.Keycode, repeat uint8) sdl.Event {
		return &sdl.KeyboardEvent{Type: sdl.KEYDOWN, Repeat: repeat, Keysym: sdl.Keysym{Sym: sym}}
	}
	for _, c := range []struct {
		name string
		ev   sdl.Event
		want startInput
	}{
		{"A pressed", button(sdl.CONTROLLERBUTTONDOWN, sdl.CONTROLLER_BUTTON_B), inA},
		{"A released", button(sdl.CONTROLLERBUTTONUP, sdl.CONTROLLER_BUTTON_B), inNone},
		{"B pressed", button(sdl.CONTROLLERBUTTONDOWN, sdl.CONTROLLER_BUTTON_A), inB},
		{"B released", button(sdl.CONTROLLERBUTTONUP, sdl.CONTROLLER_BUTTON_A), inNone},
		{"X pressed", button(sdl.CONTROLLERBUTTONDOWN, sdl.CONTROLLER_BUTTON_Y), inX},
		{"up pressed", button(sdl.CONTROLLERBUTTONDOWN, sdl.CONTROLLER_BUTTON_DPAD_UP), inUp},
		{"down pressed", button(sdl.CONTROLLERBUTTONDOWN, sdl.CONTROLLER_BUTTON_DPAD_DOWN), inDown},
		{"Menu pressed", button(sdl.CONTROLLERBUTTONDOWN, menuButton), inQuit},
		{"Y pressed", button(sdl.CONTROLLERBUTTONDOWN, sdl.CONTROLLER_BUTTON_X), inNone},
		{"Enter", key(sdl.K_RETURN, 0), inA},
		{"Enter repeating", key(sdl.K_RETURN, 1), inNone},
		{"Backspace", key(sdl.K_BACKSPACE, 0), inB},
		{"Backspace repeating", key(sdl.K_BACKSPACE, 1), inNone},
		{"x", key(sdl.K_x, 0), inX},
		{"arrow down", key(sdl.K_DOWN, 0), inDown},
		{"Escape", key(sdl.K_ESCAPE, 0), inQuit},
		{"window closed", &sdl.QuitEvent{Type: sdl.QUIT}, inQuit},
	} {
		if got := startEvent(c.ev); got != c.want {
			t.Errorf("%s: %v, want %v", c.name, got, c.want)
		}
	}
}
