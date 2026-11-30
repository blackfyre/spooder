package main

import (
	"errors"
	"strings"

	"github.com/veandco/go-sdl2/sdl"
	"github.com/veandco/go-sdl2/ttf"

	"github.com/blackfyre/spooder/desktop/handheld/internal/padmap"
	"github.com/blackfyre/spooder/desktop/handheld/internal/wlan"
)

// The start screen (openspec changes handheld-start-screen and
// handheld-session-log): before the pak drives, the start check under way,
// its failure (the join message, or any other start-up error) or the ready
// state, each with its keys, and the settings screen, in the drive screen's
// Blackfyre look and drawn by its parts.

// startPage is what the start screen shows outside the settings screen.
type startPage struct {
	kicker   string // the panel's kicker: JOIN, START or READY
	message  string
	checking bool // a start check is under way: no keys
	keys     []footKey
}

// footKey is a keycap along the bottom and what it does.
type footKey struct {
	k    key
	does string
}

// The keys of a failed start and of the ready state.
var (
	failedKeys = []footKey{{key{"A", padmap.HandA}, "RETRY"}, {key{"X", padmap.HandX}, "SETTINGS"}, {key{"B", padmap.HandB}, "QUIT"}}
	readyKeys  = []footKey{{key{"A", padmap.HandA}, "DRIVE"}, {key{"X", padmap.HandX}, "SETTINGS"}, {key{"B", padmap.HandB}, "QUIT"}}
)

// checkingPage is the start screen while app.Start runs: on the device the
// WiFi check (whose lease renewal can take seconds), else opening the link.
func checkingPage(device bool, addr string) startPage {
	if device {
		return startPage{kicker: "JOIN", message: "Checking the WiFi network…", checking: true}
	}
	return startPage{kicker: "START", message: "Opening the link to " + addr + "…", checking: true}
}

// failedPage is the start screen for a failed start: the join message under
// JOIN, any other error under START.
func failedPage(err error) startPage {
	var nj *wlan.NotJoinedError
	if errors.As(err, &nj) {
		return startPage{kicker: "JOIN", message: err.Error(), keys: failedKeys}
	}
	return startPage{kicker: "START", message: err.Error(), keys: failedKeys}
}

// readyPage is the ready state: the bridge's network the check passed on
// (off the device, the address it drives), and nothing sent until A.
func readyPage(device bool, network, addr string) startPage {
	on := "On " + network + "."
	if !device {
		on = "Ready to drive " + addr + "."
	}
	return startPage{kicker: "READY", message: on + " Nothing is sent until you press A to drive.", keys: readyKeys}
}

// eventSink takes SDL events: the pad, which reopens the controller when
// one is added or removed.
type eventSink interface{ event(sdl.Event) bool }

// discardPresses empties SDL's queue after a start check. The check blocks
// the main thread, so the presses queued meanwhile were made while the
// check showed, not the screen it leads to: acted on, an A pressed during
// the check would drive as soon as the ready state appeared. Every event
// still reaches sink (controllers added or removed); a quit (Menu, Escape,
// a signal) is kept and reported.
func discardPresses(sink eventSink) (quit bool) {
	for ev := sdl.PollEvent(); ev != nil; ev = sdl.PollEvent() {
		sink.event(ev)
		if startEvent(ev) == inQuit {
			quit = true
		}
	}
	return quit
}

// startEvent reads one SDL event on the start and settings screens (design
// D6): presses of A, B, X and the D-pad, and Menu, closing the window or
// Escape to quit; on a desktop keyboard Enter is A, Backspace B, X X and the
// arrows the D-pad. Only presses act (key-down events without repeat), so a
// button still held from launching the pak, or from the settings screen,
// does nothing until pressed again.
func startEvent(ev sdl.Event) startInput {
	switch e := ev.(type) {
	case *sdl.QuitEvent:
		return inQuit
	case *sdl.ControllerButtonEvent:
		if e.Type != sdl.CONTROLLERBUTTONDOWN {
			return inNone
		}
		b := sdl.GameControllerButton(e.Button)
		if b == menuButton {
			return inQuit
		}
		switch handButton(b) {
		case padmap.HandA:
			return inA
		case padmap.HandB:
			return inB
		case padmap.HandX:
			return inX
		case padmap.HandUp:
			return inUp
		case padmap.HandDown:
			return inDown
		}
	case *sdl.KeyboardEvent:
		if e.Type != sdl.KEYDOWN || e.Repeat != 0 {
			return inNone
		}
		switch e.Keysym.Sym {
		case sdl.K_ESCAPE:
			return inQuit
		case sdl.K_RETURN, sdl.K_KP_ENTER:
			return inA
		case sdl.K_BACKSPACE:
			return inB
		case sdl.K_x:
			return inX
		case sdl.K_UP:
			return inUp
		case sdl.K_DOWN:
			return inDown
		}
	}
	return inNone
}

// handButton is the TrimUI control an SDL controller button is (pad.go's
// table), or 0.
func handButton(b sdl.GameControllerButton) padmap.Buttons {
	for _, e := range buttonTable {
		if e.sdl == b {
			return e.hand
		}
	}
	return 0
}

// wrap breaks str at spaces into lines at most width wide in f (design D2).
// A word wider than width stays on its own line, for text to shorten.
func wrap(f *ttf.Font, str string, width int32) []string {
	var lines []string
	line := ""
	for _, word := range strings.Fields(str) {
		next := word
		if line != "" {
			next = line + " " + word
		}
		if line != "" && textWidth(f, next) > width {
			lines = append(lines, line)
			line = word
			continue
		}
		line = next
	}
	if line != "" {
		lines = append(lines, line)
	}
	return lines
}

// startPanel is the start screen's panel: its position, and the message's
// inner width.
func (l layout) startPanel() (x, y, w, h, innerW int32) {
	x, y = l.left, l.bodyY
	w, h = l.w-2*l.gap(margin), l.bodyBottom-l.bodyY
	return x, y, w, h, w - 2*l.gap(panelPad)
}

// start draws the start screen: the title, one panel with the page's
// message, and, unless a check is under way, the keycaps, pressed while
// held.
func (s *screen) start(p startPage, held padmap.Buttons) {
	l := s.l
	s.fill(0, 0, l.w, l.h, 0, colWindow)
	s.title()
	x, y, w, h, iw := l.startPanel()
	ty := s.panel(x, y, w, h, "01", p.kicker, colMuted)
	ix := x + l.gap(panelPad)
	bottom := y + h - l.gap(panelPad)
	lh := int32(s.f.value.LineSkip())
	for _, line := range wrap(s.f.value, p.message, iw) {
		if ty+lh > bottom {
			break
		}
		s.text(s.f.value, line, ix, ty, iw, colText)
		ty += lh
	}
	if !p.checking {
		s.startFooter(p.keys, held)
	}
	s.endFrame()
	s.win.Present()
}

// startFooter draws the start screen's keycaps and what they do, as the
// drive screen's footer does.
func (s *screen) startFooter(keys []footKey, held padmap.Buttons) {
	l := s.l
	x, y := l.left, l.footerY
	ty := y + (l.gap(keyHeight)-l.microH)/2
	for i, sk := range keys {
		if i > 0 {
			x += l.gap(28)
		}
		x += s.keycap(x, y, sk.k.label, held&sk.k.b != 0) + l.gap(10)
		x += s.tracked(s.f.micro, sk.does, x, ty, colMuted, trackLabel)
	}
}
