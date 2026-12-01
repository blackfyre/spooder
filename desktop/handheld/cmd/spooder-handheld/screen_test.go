package main

import (
	"math"
	"slices"
	"strings"
	"testing"
	"time"

	"github.com/veandco/go-sdl2/sdl"
	"github.com/veandco/go-sdl2/ttf"

	"github.com/blackfyre/spooder/desktop/handheld/internal/app"
	"github.com/blackfyre/spooder/desktop/handheld/internal/feedback"
	"github.com/blackfyre/spooder/desktop/handheld/internal/padmap"
	"github.com/blackfyre/spooder/desktop/handheld/internal/recorder"
	"github.com/blackfyre/spooder/desktop/handheld/internal/settings"
	"github.com/blackfyre/spooder/desktop/handheld/internal/supplyband"
	"github.com/blackfyre/spooder/desktop/internal/legview"
	"github.com/blackfyre/spooder/desktop/internal/session"
)

func testFonts(t *testing.T) *fontSet {
	t.Helper()
	if err := ttf.Init(); err != nil {
		t.Fatal(err)
	}
	t.Cleanup(ttf.Quit)
	f, err := loadFonts(1)
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(f.close)
	return f
}

// The drive screen at the TrimUI's 1280×720: both right-hand panels hold
// their three rows of cells, the widest ordinary values and every label fit
// their cells, and the keycaps fit across the screen.
func TestLayoutFitsTheDevice(t *testing.T) {
	f := testFonts(t)
	l := newLayout(1280, 720, f)
	s := &screen{f: f, l: l}

	inner := l.colW - 2*l.gap(panelPad)
	requested := requestedCells(app.Requested{Mode: "Calibrate", Height: 255, Speed: 255, Gait: "Tripod", Stride: "Dynamic", StickMode: "Steer", EStop: true})
	link := linkCells(app.LinkView{SignalKnown: true, SignalDBm: -100, Telemetry: 100, Pose: 100, Diagnostics: 100, Invalid: 99999, Lost: 9999, Late: 9999, HaveFrame: true, SinceLast: 9999 * time.Second, Sent: 9999999, SendErrors: 999})
	for _, c := range []struct {
		name       string
		cells      []cell
		rows, cols int
		height     int32
	}{{"requested", requested, requestedRows, requestedCols, l.requested}, {"link", link, linkRows, linkCols, l.link}} {
		cellW := l.cellW(inner, c.cols)
		if len(c.cells) != c.rows*c.cols {
			t.Errorf("%s: %d cells, the layout has %d", c.name, len(c.cells), c.rows*c.cols)
		}
		if need := l.gridH(c.rows); need > c.height {
			t.Errorf("%s: panel %d high, its rows need %d", c.name, c.height, need)
		}
		for _, cl := range c.cells {
			w := trackedWidth(f.micro, cl.label, trackMicro)
			if len(cl.keys) > 0 {
				w += l.gap(10)
				for _, k := range cl.keys {
					w += s.hintKeyWidth(k.label) + l.gap(4)
				}
			}
			if w > cellW {
				t.Errorf("%s label %q is %d wide, cell %d", c.name, cl.label, w, cellW)
			}
			vf := f.value
			if cl.mono {
				vf = f.mono
			}
			if w := textWidth(vf, cl.value); w > cellW {
				t.Errorf("%s value %q is %d wide, cell %d", c.name, cl.value, w, cellW)
			}
		}
	}

	// The robot panel's gait, gesture and source.
	rcW := l.cellW(inner, robotCols)
	for _, cl := range robotCells(app.Robot{Have: true, Gait: "Tripod", Gesture: "say hi", Source: "conflict", BatteryMeasured: true, BatteryMv: 65535}, colText) {
		if w := textWidth(f.value, cl.value); w > rcW {
			t.Errorf("robot value %q is %d wide, cell %d", cl.value, w, rcW)
		}
	}

	// The robot's panel: the hero with its chip, the well, gait and
	// gesture, and a row of fault chips with a notice still fit.
	heroW := textWidth(f.hero, "Calibrate.") + s.chipWidth("OUTPUT SIM", true) + l.gap(16)
	if heroW > inner {
		t.Errorf("the body mode and its chip need %d, the panel has %d", heroW, inner)
	}
	used := l.bodyY + l.gap(panelPad) + l.microH + l.gap(kickerGap) - l.gap(8) + int32(f.hero.Height()) + l.gap(10) +
		l.gap(18) + l.microH + l.gap(labelGap) + int32(f.big.Height()) + l.gap(18) + l.gap(22) +
		l.cellH() + l.gap(cellGap) + l.microH + l.gap(labelGap) + l.gap(2) + l.gap(chipHeight)
	if bottom := l.bodyBottom - l.gap(panelPad) - l.microH - l.gap(12); used > bottom {
		t.Errorf("the robot panel's content ends at %d, the notice line starts at %d", used, bottom)
	}

	// The keycaps along the bottom.
	x := l.left
	for i, h := range helpKeys {
		if i > 0 {
			x += l.gap(28)
		}
		for j, k := range h.keys {
			if j > 0 {
				x += 2*l.gap(6) + trackedWidth(f.micro, "+", trackLabel)
			}
			x += s.keycapWidth(k.label)
		}
		x += l.gap(10) + max(trackedWidth(f.micro, h.does, trackLabel), trackedWidth(f.micro, h.onView, trackLabel))
	}
	if x > l.w-l.gap(margin) {
		t.Errorf("the controls end at %d, the screen's margin at %d", x, l.w-l.gap(margin))
	}

	// The driving-view page: the well and the cells beside it share the panel,
	// and the cells fit their values.
	wellH := l.bodyBottom - l.gap(panelPad) - (l.bodyY + l.gap(panelPad) + l.microH + l.gap(kickerGap))
	wellW := l.driveViewWellW(wellH)
	sideW := l.w - 2*l.gap(margin) - 2*l.gap(panelPad) - wellW - l.gap(28)
	if wellW < wellH/2 || sideW < l.colW/2 {
		t.Errorf("driving view well %d×%d, cells %d wide", wellW, wellH, sideW)
	}
	vcW := l.cellW(sideW, viewCols)
	vcs := driveViewCells(app.Robot{Have: true, Body: "Calibrate", Gait: "Tripod", Gesture: "say hi", OutputsOn: true, Simulated: true, VoltageMv: 65535, BatteryMeasured: true, BatteryMv: 65535}, colText)
	// The cells' rows and a row of fault chips fit the panel.
	if bottom, need := l.bodyBottom-l.gap(panelPad), l.bodyY+l.gap(panelPad)+l.microH+l.gap(kickerGap)+
		int32((len(vcs)+viewCols-1)/viewCols)*(l.cellH()+l.gap(cellGap))+l.microH+l.gap(labelGap)+l.gap(2)+l.gap(chipHeight); need > bottom {
		t.Errorf("the driving view's cells and faults end at %d, the panel at %d", need, bottom)
	}
	for _, cl := range vcs {
		vf := f.value
		if cl.mono {
			vf = f.mono
		}
		if w := textWidth(vf, cl.value); w > vcW {
			t.Errorf("driving view value %q is %d wide, cell %d", cl.value, w, vcW)
		}
	}

	// The low-battery fault's chip, the longest fault name, fits the
	// driving view's column and the robot panel whole.
	if w := s.chipWidth(strings.ToUpper("low battery: unplug the battery"), false); w > sideW || w > inner {
		t.Errorf("the low-battery fault chip is %d wide, the driving view's column %d, the robot panel %d", w, sideW, inner)
	}

	// The header's chips and the title share the width, with the widest
	// link chip and battery chip.
	chips := max(s.chipWidth(batteryFlatChip, false), s.chipWidth(batteryLowChip, false), s.chipWidth(batteryOffChip, false)) + s.chipWidth("SOUND OFF", false) + s.chipWidth("SIM", false) + s.chipWidth("LOG", true) + s.chipWidth("OFF NETWORK", true) + s.chipWidth("-100 DBM", true) + s.chipWidth("E-STOP OFF", false) + 6*l.gap(10)
	if title := textWidth(f.title, "Spooder."); l.left+title+l.gap(20) > l.w-l.gap(margin)-chips {
		t.Errorf("the title (%d) and the chips (%d) overlap", title, chips)
	}

	// The rejoin notice fits the robot panel's notice line unshortened.
	notice := robotNotice(app.Screen{Link: app.LinkView{OffNetwork: true, Network: "spooder-drive-ffff"}})
	ix := l.left + l.gap(panelPad)
	room := l.colW - 2*l.gap(panelPad) - trackedWidth(f.micro, "NOTICE  ", trackMicro)
	if w := textWidth(f.micro, notice); w > room {
		t.Errorf("the rejoin notice is %d wide, the line %d (from %d)", w, room, ix)
	}
}

// The log chip: recording, stopped with its reason, none while logging is
// off (openspec change handheld-session-log).
func TestLogChip(t *testing.T) {
	for _, c := range []struct {
		st   recorder.Status
		text string
		dot  sdl.Color
		ok   bool
	}{
		{recorder.Status{State: recorder.Closed}, "", sdl.Color{}, false},
		{recorder.Status{State: recorder.Opening}, "LOG", colMuted, true},
		{recorder.Status{State: recorder.Recording, Name: "handheld-000042.splog"}, "LOG", colOk, true},
		{recorder.Status{State: recorder.Stopped, Reason: "card full"}, "LOG STOPPED · CARD FULL", colWarn, true},
	} {
		text, dot, ok := logChip(c.st)
		if text != c.text || dot != c.dot || ok != c.ok {
			t.Errorf("%+v: %q %v %v, want %q %v %v", c.st, text, dot, ok, c.text, c.dot, c.ok)
		}
	}
}

// With every other chip but the battery chip shown, a stopped log's chip
// still shows LOG STOPPED, its reason shortened to leave the title its room.
// The battery chip is placed first: beside it too the log chip is shortened
// to the room left (to "LO…" with all seven chips), never overlapping the
// title.
func TestStoppedLogChipFitsTheHeader(t *testing.T) {
	f := testFonts(t)
	l := newLayout(1280, 720, f)
	s := &screen{f: f, l: l}
	others := s.chipWidth("SOUND OFF", false) + s.chipWidth("SIM", false) + s.chipWidth("OFF NETWORK", true) + s.chipWidth("-100 DBM", true) + s.chipWidth("E-STOP OFF", false) + 5*l.gap(10)
	room := l.w - l.left - l.gap(margin) - s.titleWidth() - l.gap(24) - others
	text, _, _ := logChip(recorder.Status{State: recorder.Stopped, Reason: "create /mnt/SDCARD/Spooder/logs/handheld-000042.splog: input/output error"})
	got := s.fitChip(text, true, room)
	if !strings.HasPrefix(got, "LOG STOPPED") || !strings.HasSuffix(got, "…") {
		t.Fatalf("shortened to %q in %d", got, room)
	}
	if w := s.chipWidth(got, true); w > room {
		t.Fatalf("%q is %d wide, the room %d", got, w, room)
	}
	if short := s.fitChip("LOG STOPPED · CARD FULL", true, room); short != "LOG STOPPED · CARD FULL" {
		t.Errorf("card full shortened to %q", short)
	}

	battery := max(s.chipWidth(batteryFlatChip, false), s.chipWidth(batteryLowChip, false), s.chipWidth(batteryOffChip, false))
	room -= battery + l.gap(10)
	if got := s.fitChip(text, true, room); got == "" || s.chipWidth(got, true) > room {
		t.Errorf("beside the battery chip, shortened to %q in %d", got, room)
	}
}

// The header as drawn: with the battery warning, a stopped log with a long
// reason and every other chip, the log chip is the one shortened, LOG
// STOPPED kept with the battery chip beside it; with all seven, the chips
// still leave the title its room.
func TestHeaderChipsFitWithTheBatteryAndAStoppedLog(t *testing.T) {
	f := testFonts(t)
	l := newLayout(1280, 720, f)
	s := &screen{f: f, l: l}
	stopped := recorder.Status{State: recorder.Stopped, Reason: "create /mnt/SDCARD/Spooder/logs/handheld-000042.splog: input/output error"}
	for _, c := range []struct {
		name  string
		sc    app.Screen
		whole string // a prefix the log chip keeps
	}{
		{"battery low", app.Screen{SoundOn: true, Log: stopped, Robot: app.Robot{Have: true, Battery: session.BatteryLow}}, "LOG STOPPED"},
		{"all seven", app.Screen{Log: stopped,
			Link:  app.LinkView{HaveFrame: true, OffNetwork: true, SignalKnown: true, SignalDBm: -100},
			Robot: app.Robot{Have: true, Simulated: true, Battery: session.BatteryFlat}}, "L"},
	} {
		chips := s.headerChips(c.sc)
		var width int32
		log := ""
		for _, ch := range chips {
			width += s.chipWidth(ch.text, ch.dot != nil) + l.gap(10)
			if strings.HasPrefix(ch.text, "LO") {
				log = ch.text
			}
		}
		if chips[0].text != batteryLowChip && chips[0].text != batteryFlatChip {
			t.Errorf("%s: the first chip is %q, not the battery's", c.name, chips[0].text)
		}
		if !strings.HasPrefix(log, c.whole) || !strings.HasSuffix(log, "…") {
			t.Errorf("%s: the log chip reads %q", c.name, log)
		}
		if l.left+s.titleWidth()+l.gap(24) > l.w-l.gap(margin)-width+l.gap(10) {
			t.Errorf("%s: the chips (%d) reach the title", c.name, width)
		}
	}
}

// The settings screen's rows, the log folder and a notice fit its panel,
// and its keys and the start screen's fit across the screen.
func TestSettingsScreenFits(t *testing.T) {
	f := testFonts(t)
	l := newLayout(1280, 720, f)
	s := &screen{f: f, l: l}
	_, y, _, h, iw := l.startPanel()
	top := y + l.gap(panelPad) + l.microH + l.gap(kickerGap)
	rows := top + 3*(l.settingsRowH()+l.gap(8))
	if bottom := y + h - l.gap(panelPad) - 2*l.microH - l.gap(12); rows > bottom {
		t.Errorf("the rows end at %d, the folder and notice lines start at %d", rows, bottom)
	}
	labelW, valueW := l.gap(260), iw-l.gap(24)-l.gap(260)-l.gap(16)
	for _, label := range []string{"LOGGING", "SOUND", "DELETE LOGS"} {
		if w := trackedWidth(f.micro, label, trackMicro); w > labelW-l.gap(16) {
			t.Errorf("label %s is %d wide, room %d", label, w, labelW)
		}
	}
	if v := "Press A again to delete 999 logs · 999 MB"; textWidth(f.value, v) > valueW {
		t.Errorf("%q is wider than %d", v, valueW)
	}
	m := settings.New(recorder.SettingIn(t.TempDir()), feedback.SettingIn(t.TempDir()), "")
	for _, keys := range [][]footKey{failedKeys, readyKeys, settingsKeys(m, time.Now())} {
		x := l.left
		for i, k := range keys {
			if i > 0 {
				x += l.gap(28)
			}
			x += s.keycapWidth(k.k.label) + l.gap(10) + trackedWidth(f.micro, k.does, trackLabel)
		}
		if x > l.w-l.gap(margin) {
			t.Errorf("keys %v end at %d", keys, x)
		}
	}
}

// Off the network the run started on, the driving view's title names the
// network to rejoin, before the pose's state.
func TestDriveViewTitleOffNetwork(t *testing.T) {
	sc := app.Screen{Pose: app.Pose{Have: true, Stale: true}}
	if got, _ := driveViewTitle(sc); got != "DRIVING VIEW · STALE" {
		t.Fatalf("on the network: %q", got)
	}
	sc.Link = app.LinkView{OffNetwork: true, Network: "spooder-drive-1a2b"}
	if got, c := driveViewTitle(sc); got != "DRIVING VIEW · REJOIN spooder-drive-1a2b" || c != colWarn {
		t.Fatalf("off the network: %q", got)
	}
}

// Off the network the run started on, the robot panel's notice names it in
// place of any other notice (openspec change handheld-network-check).
func TestRobotNoticeOffNetwork(t *testing.T) {
	sc := app.Screen{Notice: "send: network is unreachable"}
	if got := robotNotice(sc); got != sc.Notice {
		t.Fatalf("on the network: %q, want the notice", got)
	}
	sc.Link = app.LinkView{OffNetwork: true, Network: "spooder-drive-1a2b", NowOn: "Home WiFi"}
	if got := robotNotice(sc); !strings.Contains(got, "spooder-drive-1a2b") || !strings.Contains(got, "NOTHING SENT") {
		t.Fatalf("off the network: %q, want spooder-drive-1a2b and NOTHING SENT", got)
	}
}

// The battery state on the screen (design D8 of low-battery-shutdown): the
// header's chip, drawn on both pages, and the battery cell on each page.
func TestBatteryChipAndCell(t *testing.T) {
	for _, c := range []struct {
		name      string
		rb        app.Robot
		chip      string
		face      sdl.Color
		value     string
		cellColor sdl.Color
	}{
		{"no telemetry", app.Robot{}, "", sdl.Color{}, "—", colText},
		{"ok", app.Robot{Have: true, Battery: session.BatteryOK, BatteryMeasured: true, BatteryMv: 8200}, "", sdl.Color{}, "8.20 V", colText},
		{"off", app.Robot{Have: true, Battery: session.BatteryOff}, "BATT OFF", colChip, "Off", colText},
		{"low", app.Robot{Have: true, Battery: session.BatteryLow, BatteryMeasured: true, BatteryMv: 7100}, "LOW BATT - CHARGE", colWarn, "7.10 V", colWarn},
		{"flat", app.Robot{Have: true, Battery: session.BatteryFlat, BatteryMeasured: true, BatteryMv: 6980}, "BATTERY FLAT - UNPLUG", colAccent, "6.98 V", colAccentTxt},
		{"flat, measurement lost", app.Robot{Have: true, Battery: session.BatteryFlat}, "BATTERY FLAT - UNPLUG", colAccent, "—", colAccentTxt},
		{"low, stale", app.Robot{Have: true, Stale: true, Battery: session.BatteryLow, BatteryMeasured: true, BatteryMv: 7100}, "LOW BATT - CHARGE", colWarn, "7.10 V", colText},
	} {
		text, face, _, ok := batteryChip(c.rb)
		if ok != (c.chip != "") || text != c.chip || (ok && face != c.face) {
			t.Errorf("%s: chip %q (%v, shown %v), want %q (%v)", c.name, text, face, ok, c.chip, c.face)
		}
		for page, cs := range map[string][]cell{"robot panel": robotCells(c.rb, colText), "driving view": driveViewCells(c.rb, colText)} {
			cl := cs[len(cs)-1]
			if cl.label != "BATTERY" || cl.value != c.value || cl.colour != c.cellColor {
				t.Errorf("%s, %s: cell %+v, want BATTERY %q in %v", c.name, page, cl, c.value, c.cellColor)
			}
		}
	}
}

func TestSignalTone(t *testing.T) {
	for _, c := range []struct {
		known bool
		dbm   int
		want  sdl.Color
	}{
		{false, -40, colMuted},
		{true, -40, colOk},
		{true, signalGood, colOk},
		{true, signalGood - 1, colWarn},
		{true, signalWeak, colWarn},
		{true, signalWeak - 1, colAccent},
	} {
		if got := signalTone(c.known, c.dbm); got != c.want {
			t.Errorf("signalTone(%v, %d) = %v, want %v", c.known, c.dbm, got, c.want)
		}
	}
}

func TestFitShortensWithEllipsis(t *testing.T) {
	f := testFonts(t)
	long := strings.Repeat("overcurrent, ", 10)
	got := fit(f.mono, long, 200)
	if !strings.HasSuffix(got, "…") || textWidth(f.mono, got) > 200 {
		t.Errorf("fit(%q) = %q, %d wide", long, got, textWidth(f.mono, got))
	}
	if got := fit(f.mono, "Stand", 200); got != "Stand" {
		t.Errorf("fit(Stand) = %q", got)
	}
}

// Tracking widens text by the tracking between each pair of characters.
func TestTrackedWidthAddsTracking(t *testing.T) {
	f := testFonts(t)
	plain := trackedWidth(f.micro, "LINK", 0)
	if got, want := trackedWidth(f.micro, "LINK", trackMicro), plain+3*tracking(f.micro, trackMicro); got != want {
		t.Errorf("tracked LINK = %d, want %d", got, want)
	}
}

// The chase camera looks at its target from behind and above: the target
// draws at the centre, the front higher than the rear, the robot's right on
// the right, the rear (nearer) larger than the front, and every point within
// the legs' reach in front of the camera.
func TestChaseCamera(t *testing.T) {
	if q, d := chase.project(chaseTarget); math.Abs(q.X) > 1e-9 || math.Abs(q.Y) > 1e-9 || math.Abs(d-chaseDistance) > 1e-9 {
		t.Errorf("target projects to %v at depth %.1f", q, d)
	}
	front, df := chase.project(legview.Point3{Y: 200})
	rear, dr := chase.project(legview.Point3{Y: -200})
	if front.Y <= rear.Y || df <= dr {
		t.Errorf("front %v at %.0f, rear %v at %.0f: want the front higher and farther", front, df, rear, dr)
	}
	if right, _ := chase.project(legview.Point3{X: 200}); right.X <= 0 {
		t.Errorf("the robot's right projects to %v", right)
	}
	lo, hi := reachBox()
	for _, x := range []float64{lo.X, hi.X} {
		for _, y := range []float64{lo.Y, hi.Y} {
			for _, z := range []float64{lo.Z, hi.Z} {
				if _, d := chase.project(legview.Point3{X: x, Y: y, Z: z}); d <= 0 {
					t.Errorf("corner (%.0f, %.0f, %.0f) behind the camera", x, y, z)
				}
			}
		}
	}
}

// The driving view names the gesture the robot plays beside its body mode
// (design D1 of handheld-observations): from fresh telemetry, None when
// none plays, a dash without telemetry.
func TestDriveViewNamesGesture(t *testing.T) {
	value := func(cs []cell, label string) (string, bool) {
		for _, c := range cs {
			if c.label == label {
				return c.value, true
			}
		}
		return "", false
	}
	for _, c := range []struct {
		rb   app.Robot
		want string
	}{
		{app.Robot{Have: true, Body: "Perform", Gesture: "say hi", GestureID: 1}, "say hi"},
		{app.Robot{Have: true, Body: "Stand"}, "None"},
		{app.Robot{}, "—"},
	} {
		cs := driveViewCells(c.rb, colText)
		got, ok := value(cs, "GESTURE")
		if !ok || got != c.want {
			t.Errorf("driving view with %+v: gesture %q (shown %v), want %q", c.rb, got, ok, c.want)
		}
		if i := slices.IndexFunc(cs, func(c cell) bool { return c.label == "GESTURE" }); i != 1 {
			t.Errorf("the gesture is cell %d, want 1, beside the body mode", i)
		}
	}
}

// A requested value's hint key presses while its control is held, as the
// footer's keycaps do, except while Select or L2 turns the control to
// another function (design D2 of handheld-observations).
func TestHintKeysPressWhileHeld(t *testing.T) {
	for _, c := range []struct {
		b, held padmap.Buttons
		want    bool
	}{
		{padmap.HandUp, padmap.HandUp, true},
		{padmap.HandUp, padmap.HandDown, false},
		{padmap.HandUp, 0, false},
		{padmap.HandL1, padmap.HandL1 | padmap.HandR1, true},
		{padmap.HandY, padmap.HandY, true},
		{padmap.HandY, padmap.HandSelect | padmap.HandY, false},
		{padmap.HandStart, padmap.HandSelect | padmap.HandStart, false},
		{padmap.HandX, padmap.HandSelect | padmap.HandX, false},
		{padmap.HandB, padmap.HandSelect | padmap.HandB, false},
		{padmap.HandUp, padmap.HandSelect | padmap.HandUp, true},
		{padmap.HandB, padmap.HandL2 | padmap.HandB, false},
		{padmap.HandX, padmap.HandL2 | padmap.HandX, false},
		{padmap.HandStart, padmap.HandL2 | padmap.HandStart, true},
		{0, padmap.HandA, false},
	} {
		if got := hintPressed(c.b, c.held); got != c.want {
			t.Errorf("hintPressed(%b, held %b) = %v, want %v", c.b, c.held, got, c.want)
		}
	}
	// Every requested value's keys name a control, so each can press.
	for _, cl := range requestedCells(app.Requested{}) {
		for _, k := range cl.keys {
			if k.b == 0 {
				t.Errorf("%s key %q has no control", cl.label, k.label)
			}
		}
	}
}

// The supply voltage and current take their band's colour from the robot's
// reported limits while telemetry is fresh (design D3 of
// handheld-observations): the value tone without limits, muted while stale.
func TestSupplyColoursByBand(t *testing.T) {
	limits := supplyband.Limits{BrownoutMv: 4800, MinMv: 5200, MaxMv: 6800, SustainedCurrentMa: 6000, TripCurrentMa: 9000}
	for _, c := range []struct {
		name         string
		rb           app.Robot
		volts, amps  sdl.Color
		driveSupplyC sdl.Color
	}{
		{"ok", app.Robot{Have: true, VoltageMv: 6000, CurrentMa: 2000, SupplyLimits: limits}, colOk, colOk, colOk},
		{"warning", app.Robot{Have: true, VoltageMv: 5400, CurrentMa: 6500, SupplyLimits: limits}, colWarn, colWarn, colWarn},
		{"fault", app.Robot{Have: true, VoltageMv: 5100, CurrentMa: 9500, SupplyLimits: limits}, colAccentTxt, colAccentTxt, colAccentTxt},
		{"no limits", app.Robot{Have: true, VoltageMv: 6000, CurrentMa: 2000}, colText, colText, colText},
		{"stale", app.Robot{Have: true, Stale: true, VoltageMv: 5100, CurrentMa: 9500, SupplyLimits: limits}, colMuted, colMuted, colMuted},
	} {
		val := colText
		if c.rb.Stale {
			val = colMuted
		}
		if v, a := supplyColours(c.rb, val); v != c.volts || a != c.amps {
			t.Errorf("%s: colours %v, %v, want %v, %v", c.name, v, a, c.volts, c.amps)
		}
		for _, cl := range driveViewCells(c.rb, val) {
			if cl.label == "SUPPLY" && cl.colour != c.driveSupplyC {
				t.Errorf("%s: driving view supply %v, want %v", c.name, cl.colour, c.driveSupplyC)
			}
		}
	}
}
