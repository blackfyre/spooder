package main

import (
	"context"
	"errors"
	"net"
	"os"
	"path/filepath"
	"slices"
	"strings"
	"sync"
	"sync/atomic"
	"testing"
	"time"

	"github.com/veandco/go-sdl2/sdl"

	"github.com/blackfyre/spooder/desktop/handheld/internal/app"
	"github.com/blackfyre/spooder/desktop/handheld/internal/feedback"
	"github.com/blackfyre/spooder/desktop/handheld/internal/padmap"
	"github.com/blackfyre/spooder/desktop/handheld/internal/recorder"
	"github.com/blackfyre/spooder/desktop/handheld/internal/settings"
	"github.com/blackfyre/spooder/desktop/handheld/internal/wlan"
	"github.com/blackfyre/spooder/desktop/internal/protocol"
)

func writeFile(dir, name string) error {
	return os.WriteFile(filepath.Join(dir, name), []byte("x"), 0o644)
}

func testSettings(t *testing.T) func() *settings.Model {
	dir := t.TempDir()
	return func() *settings.Model {
		return settings.New(recorder.SettingIn(dir), feedback.SettingIn(dir), "")
	}
}

// The start screen's transitions, on their own (design D6).
func TestStartTransitions(t *testing.T) {
	now := time.Unix(1000, 0)
	notJoined := &wlan.NotJoinedError{Network: "Home WiFi"}
	type step struct {
		ev    startEv
		state startState
		eff   startEffect
	}
	press := func(in startInput) startEv { return startEv{in: in, now: now} }
	passed := func(network string) startEv { return startEv{in: inChecked, network: network} }
	failed := startEv{in: inChecked, err: notJoined}
	for _, c := range []struct {
		name  string
		steps []step
	}{
		{"first check fails, retry passes, drive", []step{
			{press(inA), startChecking, effNone}, // a press while the check runs does nothing
			{failed, startFailed, effNone},
			{press(inA), startChecking, effCheck},
			{passed("spooder-drive-1a2b"), startReady, effClose},
			{press(inA), startChecking, effCheck},
			{passed("spooder-drive-1a2b"), startChecking, effDrive},
		}},
		{"network changed in the ready state", []step{
			{passed("spooder-drive-1a2b"), startReady, effClose},
			{press(inA), startChecking, effCheck},
			{failed, startFailed, effNone},
		}},
		{"another bridge's network in the ready state", []step{
			{passed("spooder-drive-1a2b"), startReady, effClose},
			{press(inA), startChecking, effCheck},
			{passed("spooder-drive-9f9f"), startReady, effClose},
			{press(inA), startChecking, effCheck},
			{passed("spooder-drive-9f9f"), startChecking, effDrive},
		}},
		{"off the device the address is the same each time", []step{
			{passed(""), startReady, effClose},
			{press(inA), startChecking, effCheck},
			{passed(""), startChecking, effDrive},
		}},
		{"settings from the ready state and back", []step{
			{passed("spooder-drive-1a2b"), startReady, effClose},
			{press(inX), startSettings, effNone},
			{press(inDown), startSettings, effNone},
			{press(inB), startReady, effNone},
			// B held from the settings screen sends no second press: the
			// start screen waits.
			{press(inNone), startReady, effNone},
			{press(inB), startReady, effQuit},
		}},
		{"settings from the failed state and back", []step{
			{failed, startFailed, effNone},
			{press(inX), startSettings, effNone},
			{press(inA), startSettings, effNone}, // switches logging, stays
			{press(inB), startFailed, effNone},
		}},
		{"Menu quits from every screen shown", []step{
			{passed("spooder-drive-1a2b"), startReady, effClose},
			{press(inX), startSettings, effNone},
			{press(inQuit), startSettings, effQuit},
		}},
		{"B quits the join message", []step{
			{failed, startFailed, effNone},
			{press(inB), startFailed, effQuit},
		}},
	} {
		m := newStartModel(true, "", testSettings(t))
		for i, s := range c.steps {
			eff := m.transition(s.ev)
			if eff != s.eff || m.state != s.state {
				t.Fatalf("%s, step %d (%v): %v and %v, want %v and %v", c.name, i, s.ev.in, m.state, eff, s.state, s.eff)
			}
		}
	}
}

// B during a pending delete only cancels: the settings screen stays.
func TestBCancelsPendingDeleteOnTheSettingsScreen(t *testing.T) {
	dir := t.TempDir()
	logs := t.TempDir()
	open := func() *settings.Model {
		return settings.New(recorder.SettingIn(dir), feedback.SettingIn(dir), logs)
	}
	if err := writeFile(logs, "handheld-000001.splog"); err != nil {
		t.Fatal(err)
	}
	now := time.Unix(1000, 0)
	m := newStartModel(true, "", open)
	m.transition(startEv{in: inChecked, network: "spooder-drive-1a2b"})
	for _, in := range []startInput{inX, inDown, inDown, inA} {
		m.transition(startEv{in: in, now: now})
	}
	if m.settings.Confirm(now) != settings.Asking {
		t.Fatal("the delete is not asking")
	}
	m.transition(startEv{in: inB, now: now})
	if m.state != startSettings || m.settings.Confirm(now) != settings.Idle || m.settings.Logs().Count != 1 {
		t.Fatalf("after B: %v, %v, %+v", m.state, m.settings.Confirm(now), m.settings.Logs())
	}
}

// fakeRunner answers the start check's commands, wlan0 on network, and
// records them.
type fakeRunner struct {
	mu        sync.Mutex
	network   string
	calls     []string
	restoreOK bool   // false: setting power saving on fails
	ps        string // wlan0's power saving now: "on" at launch
}

func (f *fakeRunner) Run(_ context.Context, name string, args ...string) ([]byte, error) {
	cmd := strings.Join(append([]string{name}, args...), " ")
	f.mu.Lock()
	defer f.mu.Unlock()
	f.calls = append(f.calls, cmd)
	switch cmd {
	case "iw dev wlan0 get power_save":
		return []byte("Power save: " + f.ps + "\n"), nil
	case "iw dev wlan0 set power_save on":
		if !f.restoreOK {
			return nil, errors.New("exit status 1")
		}
		f.ps = "on"
	case "iw dev wlan0 set power_save off":
		f.ps = "off"
	case "iw dev wlan0 link":
		if f.network == "" {
			return []byte("Not connected.\n"), nil
		}
		return []byte("Connected to 02:00:00:00:00:00 (on wlan0)\n\tSSID: " + f.network + "\n\tsignal: -50 dBm\n"), nil
	}
	return nil, nil
}

func (f *fakeRunner) moveTo(network string) {
	f.mu.Lock()
	f.network = network
	f.mu.Unlock()
}

// powerSave is wlan0's power-saving setting now.
func (f *fakeRunner) powerSave() string {
	f.mu.Lock()
	defer f.mu.Unlock()
	return f.ps
}

func (f *fakeRunner) setRestoreOK(ok bool) {
	f.mu.Lock()
	f.restoreOK = ok
	f.mu.Unlock()
}

// flowRig is the start flow over the real app.Start on the device, with a
// fake wlan0 and a loopback listener standing in for the bridge.
type flowRig struct {
	t      *testing.T
	run    *fakeRunner
	bridge *net.UDPConn
	flow   *startFlow
	mu     sync.Mutex
	socks  []*net.UDPAddr // the local address of every session started
}

func newFlowRig(t *testing.T, network string) *flowRig {
	t.Helper()
	bridge, err := net.ListenUDP("udp", &net.UDPAddr{IP: net.IPv4(127, 0, 0, 1)})
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(func() { bridge.Close() })
	r := &flowRig{t: t, run: &fakeRunner{network: network, restoreOK: true, ps: "on"}, bridge: bridge}
	cfg := app.Config{Device: true, Addr: bridge.LocalAddr().String()}
	sys := app.System{
		Runner:   r.run,
		Addrs:    func(string) ([]net.IP, error) { return []net.IP{net.ParseIP("192.168.4.2")}, nil },
		ReadFile: func(string) ([]byte, error) { return nil, errors.New("none") },
	}
	r.flow = &startFlow{
		m: newStartModel(true, cfg.Addr, testSettings(t)),
		start: func(ctx context.Context) (*app.Session, error) {
			s, err := app.Start(ctx, cfg, sys)
			if err == nil {
				r.mu.Lock()
				r.socks = append(r.socks, s.Link.LocalAddr().(*net.UDPAddr))
				r.mu.Unlock()
			}
			return s, err
		},
	}
	return r
}

// holdsNothing checks that no session's socket is open (its local address
// can be bound again) and power saving is restored (on, as read at launch).
func (r *flowRig) holdsNothing(where string) {
	r.t.Helper()
	r.mu.Lock()
	socks := slices.Clone(r.socks)
	r.mu.Unlock()
	if len(socks) == 0 {
		r.t.Fatalf("%s: no session was started", where)
	}
	for _, a := range socks {
		c, err := net.ListenUDP("udp", a)
		if err != nil {
			r.t.Fatalf("%s: a session's socket %v is still open: %v", where, a, err)
		}
		c.Close()
	}
	if ps := r.run.powerSave(); ps != "on" {
		r.t.Fatalf("%s: power saving %q, want restored on", where, ps)
	}
}

// nothingSent checks that no datagram reached the bridge.
func (r *flowRig) nothingSent(where string) {
	r.t.Helper()
	_ = r.bridge.SetReadDeadline(time.Now().Add(250 * time.Millisecond))
	buf := make([]byte, 64)
	if n, _, err := r.bridge.ReadFromUDP(buf); err == nil {
		r.t.Fatalf("%s: %d bytes sent", where, n)
	}
}

func (r *flowRig) press(in startInput) (*app.Session, bool) {
	return r.flow.apply(context.Background(), startEv{in: in, now: time.Now()}, nil)
}

// The ready state and the settings screen hold nothing, nothing is sent
// before A, and A runs the check again and drives on the named network.
func TestReadyAndSettingsHoldNothing(t *testing.T) {
	r := newFlowRig(t, "spooder-drive-1a2b")
	if s, done := r.flow.check(context.Background()); s != nil || done {
		t.Fatal("drove without a press of A")
	}
	if r.flow.m.state != startReady || r.flow.m.network != "spooder-drive-1a2b" {
		t.Fatalf("%v on %q, want ready on spooder-drive-1a2b", r.flow.m.state, r.flow.m.network)
	}
	if p := r.flow.m.view(); !strings.Contains(p.message, "spooder-drive-1a2b") || p.kicker != "READY" {
		t.Fatalf("ready page %+v", p)
	}
	r.holdsNothing("ready")
	r.press(inX)
	if r.flow.m.state != startSettings {
		t.Fatal("X did not open the settings")
	}
	r.holdsNothing("settings")
	// A suspend from the settings screen runs at once, with power saving
	// restored, and the settings screen shows again after it.
	var current atomic.Pointer[app.App]
	var ran []string
	pressPower(&current, false, func(c string) error {
		ran = append(ran, c)
		if ps := r.run.powerSave(); ps != "on" {
			t.Errorf("power saving %q when the suspend script runs", ps)
		}
		return nil
	})
	if len(ran) != 1 || ran[0] != app.SuspendScript || r.flow.m.state != startSettings {
		t.Fatalf("suspend ran %q, then %v", ran, r.flow.m.state)
	}
	r.press(inB)
	r.nothingSent("before A")

	r.run.mu.Lock()
	before := len(r.run.calls)
	r.run.mu.Unlock()
	s, done := r.press(inA)
	if s == nil || !done {
		t.Fatalf("A in the ready state: %v, %v", s, done)
	}
	defer s.Close()
	r.run.mu.Lock()
	again := strings.Join(r.run.calls[before:], "\n")
	r.run.mu.Unlock()
	if !strings.Contains(again, "iw dev wlan0 link") {
		t.Fatal("A did not run the start check again")
	}
	if r.run.powerSave() != "off" {
		t.Fatalf("power saving %q while driving, want off", r.run.powerSave())
	}
}

// wlan0 moved to a network that is not a bridge's: A shows the join
// message and sends nothing.
func TestReadyNetworkGone(t *testing.T) {
	r := newFlowRig(t, "spooder-drive-1a2b")
	r.flow.check(context.Background())
	r.run.moveTo("Home WiFi")
	if s, done := r.press(inA); s != nil || done {
		t.Fatal("drove off a bridge's network")
	}
	if p := r.flow.m.view(); r.flow.m.state != startFailed || p.kicker != "JOIN" || !strings.Contains(p.message, "Home WiFi") {
		t.Fatalf("%v: %+v, want the join message", r.flow.m.state, p)
	}
	r.holdsNothing("join message")
	r.nothingSent("join message")
}

// wlan0 moved to another bridge's network: the ready state names it and
// waits for another press of A, sending nothing.
func TestReadyAnotherBridge(t *testing.T) {
	r := newFlowRig(t, "spooder-drive-1a2b")
	r.flow.check(context.Background())
	r.run.moveTo("spooder-drive-9f9f")
	if s, done := r.press(inA); s != nil || done {
		t.Fatal("drove another bridge without a press made while its name showed")
	}
	if r.flow.m.state != startReady || !strings.Contains(r.flow.m.view().message, "spooder-drive-9f9f") {
		t.Fatalf("%v: %+v", r.flow.m.state, r.flow.m.view())
	}
	r.holdsNothing("ready on another bridge")
	r.nothingSent("ready on another bridge")
	s, done := r.press(inA)
	if s == nil || !done {
		t.Fatal("the second A did not drive")
	}
	s.Close()
}

// A session whose close fails (power saving not restored) does not leave
// the ready state shown: the start screen shows the failure, and neither X
// (the settings screen) nor A (a new check, which would read power saving
// as left off) acts until the release succeeds.
func TestReadyNotShownWhenReleaseFails(t *testing.T) {
	for _, press := range []startInput{inX, inA} {
		r := newFlowRig(t, "spooder-drive-1a2b")
		r.run.setRestoreOK(false)
		if s, done := r.flow.check(context.Background()); s != nil || done {
			t.Fatal("drove without a press of A")
		}
		if p := r.flow.m.view(); r.flow.m.state != startFailed || p.kicker != "START" || !strings.Contains(p.message, "power save") || !slices.Equal(p.keys, failedKeys) {
			t.Fatalf("%v: %+v, want the failure with A RETRY", r.flow.m.state, p)
		}
		if ps := r.run.powerSave(); ps != "off" {
			t.Fatalf("power saving %q, want left off by the failed restore", ps)
		}
		// Still failing: the press only tries the release again.
		r.press(press)
		if r.flow.m.state != startFailed {
			t.Fatalf("%v with the release failing: %v, want failed", press, r.flow.m.state)
		}
		r.nothingSent("after the failed release")
		r.run.setRestoreOK(true)
		r.press(press)
		want := map[startInput]startState{inX: startSettings, inA: startReady}[press]
		if r.flow.m.state != want {
			t.Fatalf("%v after the release: %v, want %v", press, r.flow.m.state, want)
		}
		r.holdsNothing(want.String() + " after the release")
		r.nothingSent(want.String() + " after the release")
	}
}

// The A that starts driving, still held, acts as nothing in the mapping
// until released: with L2 held it would request a gesture.
func TestHeldAIgnoredWhenDrivingStarts(t *testing.T) {
	r := newFlowRig(t, "spooder-drive-1a2b")
	r.flow.check(context.Background())
	s, _ := r.press(inA)
	if s == nil {
		t.Fatal("no session")
	}
	defer s.Close()
	held := padmap.Controls{Buttons: padmap.HandA, TriggerL: 32767}
	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()
	runErr := startDriving(ctx, s, held)
	frame := func() protocol.Command {
		t.Helper()
		_ = r.bridge.SetReadDeadline(time.Now().Add(time.Second))
		buf := make([]byte, 64)
		n, _, err := r.bridge.ReadFromUDP(buf)
		if err != nil {
			t.Fatal(err)
		}
		var d protocol.Decoder
		for _, b := range buf[:n] {
			d.Push(b)
		}
		f, ok := d.Next()
		if !ok {
			t.Fatal("not a frame")
		}
		return f.Command
	}
	for i := 0; i < 10; i++ {
		if c := frame(); c.GestureRequestCounter != 0 {
			t.Fatalf("frame %d: gesture requested by the held A: %+v", i, c)
		}
	}
	// Released, then L2 held alone and A pressed with it.
	for _, c := range []padmap.Controls{{}, {TriggerL: 32767}} {
		s.App.SetControls(c)
		for i := 0; i < 5; i++ {
			frame()
		}
	}
	s.App.SetControls(held)
	got := false
	for i := 0; i < 10 && !got; i++ {
		got = frame().GestureRequestCounter == 1
	}
	if !got {
		t.Fatal("A pressed again did not request the gesture")
	}
	cancel()
	<-runErr
}

// A press queued while a check runs does not act on the screen the check
// leads to: the flow discards it as soon as the check returns, before the
// result shows, so an A pressed during the check does not drive; a quit
// among those presses quits, holding nothing.
func TestPressesDuringACheckDiscarded(t *testing.T) {
	r := newFlowRig(t, "spooder-drive-1a2b")
	start := r.flow.start
	returned, discarded := false, false
	r.flow.start = func(ctx context.Context) (*app.Session, error) {
		s, err := start(ctx)
		returned = true
		return s, err
	}
	r.flow.afterCheck = func() bool {
		if !returned || r.flow.m.state != startChecking {
			t.Errorf("presses discarded before the check returned, or after its result showed (%v)", r.flow.m.state)
		}
		discarded = true
		return false
	}
	if s, done := r.flow.check(context.Background()); s != nil || done || !discarded {
		t.Fatalf("check: %v, %v; discarded %v", s, done, discarded)
	}
	r.flow.afterCheck = func() bool { return true } // Menu pressed during the check
	if s, done := r.press(inA); s != nil || !done {
		t.Fatalf("a quit pressed during the check: %v, %v; want quit with no session", s, done)
	}
	r.holdsNothing("quit during a check")
	r.nothingSent("quit during a check")
}

// discardPresses empties SDL's queue, handing every event to the pad and
// reporting a quit among them.
func TestDiscardPresses(t *testing.T) {
	if err := sdl.InitSubSystem(sdl.INIT_EVENTS); err != nil {
		t.Skip("no SDL events:", err)
	}
	defer sdl.QuitSubSystem(sdl.INIT_EVENTS)
	push := func(ev sdl.Event) {
		if _, err := sdl.PushEvent(ev); err != nil {
			t.Fatal(err)
		}
	}
	push(&sdl.KeyboardEvent{Type: sdl.KEYDOWN, Keysym: sdl.Keysym{Sym: sdl.K_RETURN}})
	push(&sdl.ControllerButtonEvent{Type: sdl.CONTROLLERBUTTONDOWN, Button: uint8(sdl.CONTROLLER_BUTTON_A)})
	var sink countSink
	if discardPresses(&sink) || sink.n != 2 || sdl.PollEvent() != nil {
		t.Fatalf("A presses: %d events handed to the pad, queue left non-empty or read as a quit", sink.n)
	}
	push(&sdl.KeyboardEvent{Type: sdl.KEYDOWN, Keysym: sdl.Keysym{Sym: sdl.K_ESCAPE}})
	if !discardPresses(&sink) || sdl.PollEvent() != nil {
		t.Fatal("Escape during a check not reported as a quit")
	}
}

// The start flow join uses discards an A pressed while its check runs:
// the ready state shows and waits for a press made while it shows.
func TestJoinFlowDiscardsAPressedDuringTheCheck(t *testing.T) {
	if err := sdl.InitSubSystem(sdl.INIT_EVENTS); err != nil {
		t.Skip("no SDL events:", err)
	}
	defer sdl.QuitSubSystem(sdl.INIT_EVENTS)
	r := newFlowRig(t, "spooder-drive-1a2b")
	start := r.flow.start
	var sink countSink
	r.flow = newStartFlow(r.flow.m, func(ctx context.Context) (*app.Session, error) {
		if _, err := sdl.PushEvent(&sdl.KeyboardEvent{Type: sdl.KEYDOWN, Keysym: sdl.Keysym{Sym: sdl.K_RETURN}}); err != nil {
			t.Fatal(err)
		}
		return start(ctx)
	}, &sink)
	if s, done := r.flow.check(context.Background()); s != nil || done {
		t.Fatal("drove from the first check")
	}
	if sink.n != 1 || sdl.PollEvent() != nil || r.flow.m.state != startReady {
		t.Fatalf("%d events handed to the pad, %v; want the A discarded and the ready state shown", sink.n, r.flow.m.state)
	}
	r.holdsNothing("ready")
	r.nothingSent("ready")
}

type countSink struct{ n int }

func (c *countSink) event(sdl.Event) bool { c.n++; return false }
