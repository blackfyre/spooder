package main

import (
	"context"
	"fmt"
	"os"
	"time"

	"github.com/blackfyre/spooder/desktop/handheld/internal/app"
	"github.com/blackfyre/spooder/desktop/handheld/internal/settings"
)

// The start screen's states (openspec change handheld-session-log, design
// D6): the start check under way, its failure, the ready state after a
// passed check, and the settings screen over either. One state type with
// one transition function (startModel.transition), as explicit-state-
// handheld applies the explicit-state rule to the handheld.

// startState is the start screen's state.
type startState int

const (
	// startChecking: app.Start runs (startModel.purpose says why).
	startChecking startState = iota
	// startFailed: the join message or another start-up error
	// (startModel.page).
	startFailed
	// startReady: the check passed on startModel.network; nothing is held.
	startReady
	// startSettings: the settings screen (startModel.settings), over the
	// state in startModel.back.
	startSettings
)

func (s startState) String() string {
	switch s {
	case startChecking:
		return "checking"
	case startFailed:
		return "failed"
	case startReady:
		return "ready"
	case startSettings:
		return "settings"
	}
	return fmt.Sprintf("startState(%d)", int(s))
}

// checkPurpose is why a start check runs.
type checkPurpose int

const (
	// checkShow: at launch or on retry; a pass shows the ready state.
	checkShow checkPurpose = iota
	// checkDrive: A in the ready state; a pass on startModel.want drives.
	checkDrive
)

// startInput is a press on the start screen (only presses act), or a
// check's result.
type startInput int

const (
	inNone startInput = iota
	inA
	inB
	inX
	inUp
	inDown
	inQuit // Menu, Escape, the window closed
	inChecked
	inReleaseFailed // closing a checked session failed (err): something may be held
)

func (in startInput) String() string {
	return [...]string{"none", "A", "B", "X", "up", "down", "quit", "checked", "release failed"}[in]
}

// startEv is one input to the start screen, with a check's result for
// inChecked (the session's network, "" off the device, or the error) and
// the close's error for inReleaseFailed.
type startEv struct {
	in      startInput
	now     time.Time
	network string
	err     error
}

// startEffect is what the caller does after a transition.
type startEffect int

const (
	effNone  startEffect = iota
	effCheck             // run the start check (app.Start)
	effClose             // close the checked session: the ready state holds nothing
	effDrive             // drive on the checked session
	effQuit
)

// startModel is the start screen. Data that exists in one state is kept
// beside it.
type startModel struct {
	device bool
	addr   string // off the device, the address the ready state names
	// openSettings makes the settings screen's model when it opens.
	openSettings func() *settings.Model

	state startState
	// startChecking:
	purpose checkPurpose
	want    string // checkDrive: the network the ready state named
	// startFailed (and kept beneath the settings screen):
	page startPage
	// startReady (and kept beneath the settings screen):
	network string
	// startSettings:
	back     startState // startFailed or startReady
	settings *settings.Model
}

// newStartModel is the start screen at launch: the first check under way.
func newStartModel(device bool, addr string, openSettings func() *settings.Model) *startModel {
	return &startModel{device: device, addr: addr, openSettings: openSettings, state: startChecking, purpose: checkShow}
}

// transition is the only writer of the start screen's state and holds its
// guards. It returns what the caller does next.
func (m *startModel) transition(ev startEv) startEffect {
	if ev.in == inQuit && m.state != startChecking {
		return effQuit
	}
	if ev.in == inReleaseFailed && (m.state == startReady || m.state == startFailed) {
		// The ready state and the settings screen must hold nothing: a
		// session that did not close (power saving not restored) shows as a
		// failed start, and its release is tried again before A or X act.
		m.state, m.page, m.network = startFailed, failedPage(ev.err), ""
		return effNone
	}
	switch m.state {
	case startChecking:
		if ev.in != inChecked {
			return effNone // a check is a blocking call: nothing else arrives
		}
		if ev.err != nil {
			m.state, m.page = startFailed, failedPage(ev.err)
			return effNone
		}
		if m.purpose == checkDrive && ev.network == m.want {
			return effDrive
		}
		// A first pass, or another bridge's network: name it and wait for a
		// press of A made while its name shows.
		m.state, m.network = startReady, ev.network
		return effClose
	case startFailed, startReady:
		switch ev.in {
		case inA:
			m.purpose, m.want = checkShow, ""
			if m.state == startReady {
				m.purpose, m.want = checkDrive, m.network
			}
			m.state = startChecking
			return effCheck
		case inX:
			m.back, m.settings = m.state, m.openSettings()
			m.state = startSettings
		case inB:
			return effQuit
		}
	case startSettings:
		switch ev.in {
		case inUp:
			m.settings.Up(ev.now)
		case inDown:
			m.settings.Down(ev.now)
		case inA:
			m.settings.A(ev.now)
		case inB:
			if m.settings.B(ev.now) {
				m.state, m.settings = m.back, nil
			}
		}
	}
	return effNone
}

// view is the start page to draw outside the settings screen.
func (m *startModel) view() startPage {
	switch m.state {
	case startFailed:
		return m.page
	case startReady:
		return readyPage(m.device, m.network, m.addr)
	}
	return checkingPage(m.device, m.addr)
}

// startFlow carries out the start screen's effects: it runs the start
// check, closes a session the ready state must not hold, and hands over the
// one to drive.
type startFlow struct {
	m     *startModel
	start func(context.Context) (*app.Session, error)
	// unreleased is a checked session whose close failed (power saving not
	// restored), shown as a failed start; nil when every session closed.
	// Its release is tried again before A or X act, so neither the settings
	// screen nor a new check (which would read power saving as left off)
	// starts while it holds something.
	unreleased *app.Session
	// afterCheck, when set, runs as soon as a check returns, before its
	// result shows: it discards the presses made while the check blocked
	// the main thread (none was made while the screen it leads to showed)
	// and tells whether one of them was a quit.
	afterCheck func() (quit bool)
}

// newStartFlow is the start screen's flow over start, discarding the
// presses queued during each check (discardPresses), each event handed to
// sink.
func newStartFlow(m *startModel, start func(context.Context) (*app.Session, error), sink eventSink) *startFlow {
	return &startFlow{m: m, start: start, afterCheck: func() bool { return discardPresses(sink) }}
}

// apply applies one press; before a check it calls checking (to draw the
// check under way). It returns the session to drive, or done with a nil
// session to quit.
func (f *startFlow) apply(ctx context.Context, ev startEv, checking func()) (s *app.Session, done bool) {
	if (ev.in == inA || ev.in == inX) && !f.release() {
		return nil, false
	}
	switch f.m.transition(ev) {
	case effQuit:
		return nil, true
	case effCheck:
		if checking != nil {
			checking()
		}
		return f.check(ctx)
	}
	return nil, false
}

// check runs the start check and applies its result.
func (f *startFlow) check(ctx context.Context) (*app.Session, bool) {
	s, err := f.start(ctx)
	quit := f.afterCheck != nil && f.afterCheck()
	if ctx.Err() != nil || quit {
		if err := f.close(s); err != nil {
			f.unreleased = s // the release at the end of join tries again
		}
		return nil, true
	}
	ev := startEv{in: inChecked, err: err}
	if err == nil {
		ev.network = s.Network()
	}
	switch f.m.transition(ev) {
	case effDrive:
		return s, true
	case effClose:
		if err := f.close(s); err != nil {
			f.unreleased = s
			f.m.transition(startEv{in: inReleaseFailed, err: err})
		}
	}
	return nil, false
}

// release closes the unreleased session again and tells whether nothing is
// held now; a failure shows again.
func (f *startFlow) release() bool {
	if f.unreleased == nil {
		return true
	}
	if err := f.close(f.unreleased); err != nil {
		f.m.transition(startEv{in: inReleaseFailed, err: err})
		return false
	}
	f.unreleased = nil
	return true
}

// close closes a checked session: socket closed, power saving restored.
func (f *startFlow) close(s *app.Session) error {
	if s == nil {
		return nil
	}
	err := s.Close()
	if err != nil {
		fmt.Fprintln(os.Stderr, "spooder-handheld:", err)
	}
	return err
}
