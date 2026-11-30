package ui

import (
	"fmt"
	"image"
	"image/color"

	"gioui.org/layout"
	"gioui.org/op"
	"gioui.org/unit"

	"github.com/blackfyre/spooder/desktop/internal/link"
	"github.com/blackfyre/spooder/desktop/internal/protocol"
	"github.com/blackfyre/spooder/desktop/internal/session"
)

// header: the title, then one row of controls (the ports, refresh,
// connect, the control toggle and the e-stop, all the same height and
// centred on one line) with the link state beneath it.
func (w *window) header(gtx layout.Context) layout.Dimensions {
	return layout.Flex{Alignment: layout.Start}.Layout(gtx,
		layout.Rigid(func(gtx layout.Context) layout.Dimensions {
			return stacked(gtx, 2,
				tracked(w.th, sizeLabel, w.pal.AccentText, "Calibrator"),
				w.title,
			)
		}),
		layout.Rigid(layout.Spacer{Width: 20}.Layout),
		layout.Flexed(1, func(gtx layout.Context) layout.Dimensions {
			return stacked(gtx, 6, w.controlRow, w.linkState)
		}),
	)
}

// title is the display title in Archivo, ending in an orange full stop, as
// the design system sets display titles.
func (w *window) title(gtx layout.Context) layout.Dimensions {
	return sideBySide(gtx, 0,
		textLabel(w.th, sizeTitle, w.pal.Fg, "Spooder").Layout,
		textLabel(w.th, sizeTitle, w.pal.Accent, ".").Layout,
	)
}

// controlRow: the ports (scrolling sideways, so the buttons always fit),
// refresh and connect, then the control toggle and the e-stop.
func (w *window) controlRow(gtx layout.Context) layout.Dimensions {
	snap := w.snap
	label := "Connect"
	enabled := w.portSel >= 0
	if w.device != nil {
		label, enabled = "Disconnect", true
	}
	return layout.Flex{Alignment: layout.Middle}.Layout(gtx,
		layout.Rigid(tracked(w.th, sizeLabel, w.pal.Muted, "Port")),
		layout.Rigid(layout.Spacer{Width: 8}.Layout),
		layout.Flexed(1, func(gtx layout.Context) layout.Dimensions {
			if len(w.ports) == 0 {
				return valueLabel(w.th, sizeLabel, w.pal.Muted, "no serial ports").Layout(gtx)
			}
			return w.portList.Layout(gtx, len(w.ports), func(gtx layout.Context, i int) layout.Dimensions {
				p := w.ports[i]
				kind := kindQuiet
				if i == w.portSel {
					kind = kindActive
				}
				label := p.Name
				if p.IsServo2040() {
					label += " servo 2040"
				}
				return layout.Inset{Right: 6}.Layout(gtx, w.button(&w.portClicks[i], kind, label, w.device == nil).Layout)
			})
		}),
		layout.Rigid(layout.Spacer{Width: 12}.Layout),
		layout.Rigid(w.button(&w.refresh, kindQuiet, "Refresh", w.device == nil).width(100).Layout),
		layout.Rigid(layout.Spacer{Width: 8}.Layout),
		layout.Rigid(w.button(&w.connect, kindNeutral, label, enabled).width(120).Layout),
		layout.Rigid(layout.Spacer{Width: 8}.Layout),
		layout.Rigid(w.button(&w.views, kindQuiet, "4 views", w.env.OpenViews != nil).width(90).Layout),
		layout.Rigid(layout.Spacer{Width: 24}.Layout),
		layout.Rigid(func(gtx layout.Context) layout.Dimensions {
			kind, label := kindNeutral, "Take control"
			if snap.Control {
				kind, label = kindActive, "Release control"
			}
			return w.button(&w.control, kind, label, snap.Control || snap.CanControl).width(160).Layout(gtx)
		}),
		layout.Rigid(layout.Spacer{Width: 8}.Layout),
		layout.Rigid(func(gtx layout.Context) layout.Dimensions {
			label := "E-stop · space"
			if snap.EmergencyStop {
				label = "Release e-stop · space"
			}
			return w.button(&w.estop, kindPrimary, label, true).width(200).Layout(gtx)
		}),
	)
}

// linkState: the connection's state; the message wraps, so the permission
// hint is readable at any window width.
func (w *window) linkState(gtx layout.Context) layout.Dimensions {
	snap := w.snap
	c := w.pal.Muted
	switch snap.Link.Status {
	case link.Connected:
		c = w.pal.Green
	case link.Waiting:
		c = w.pal.Yellow
	}
	return layout.Flex{}.Layout(gtx,
		layout.Rigid(func(gtx layout.Context) layout.Dimensions {
			return layout.Inset{Top: 3, Right: 8}.Layout(gtx, dot(c, 9))
		}),
		layout.Flexed(1, wrapped(valueLabel(w.th, sizeLabel, w.pal.Fg, connectionText(snap.Link)))),
	)
}

// bannerKind picks a banner's colours.
type bannerKind int

const (
	bannerAlarm   bannerKind = iota // the accent: the e-stop
	bannerWarning                   // the warning fill
	bannerNotice                    // a quiet surface: a refused action
)

type bannerSpec struct {
	kind        bannerKind
	title, body string
}

// bannerSpecs is what the banners show, in order: the e-stop, the battery
// (flat or low), a source conflict, bench simulation, stray bytes, and
// @p notice when not empty.
func bannerSpecs(snap session.Snapshot, notice string) []bannerSpec {
	var bs []bannerSpec
	if snap.EmergencyStop {
		bs = append(bs, bannerSpec{bannerAlarm, "Emergency stop",
			"The app signals an emergency stop. Releasing it does not clear the robot's fault: take control and use Clear fault."})
	}
	switch snap.Battery {
	case session.BatteryFlat:
		bs = append(bs, bannerSpec{bannerAlarm, batteryFlatTitle, batteryFlatBody})
	case session.BatteryLow:
		bs = append(bs, bannerSpec{bannerWarning, batteryLowTitle, batteryLowBody})
	}
	if snap.HaveTelemetry && snap.Source == session.SourceConflict {
		bs = append(bs, bannerSpec{bannerWarning, "Source conflict",
			"The bridge and this app both claim control, so the robot sleeps. Release control here or disconnect the gamepad."})
	}
	if simulated(snap) {
		bs = append(bs, bannerSpec{bannerWarning, simulationTitle, simulationBody})
	}
	if snap.StrayLines > 0 {
		bs = append(bs, bannerSpec{bannerWarning, "Stray 0xA5",
			fmt.Sprintf("Debug lines with a byte 0xA5 outside a frame: %d. The robot's text must be ASCII (see the log).", snap.StrayLines)})
	}
	if notice != "" {
		bs = append(bs, bannerSpec{bannerNotice, "Not done", notice})
	}
	return bs
}

// banners: the e-stop, the battery, a source conflict, bench simulation, a
// refused action.
func (w *window) banners(gtx layout.Context) layout.Dimensions {
	banner := func(bg, fg color.NRGBA, title, body string) layout.Widget {
		return func(gtx layout.Context) layout.Dimensions {
			gtx.Constraints.Min.X = gtx.Constraints.Max.X
			return panel(gtx, bg, color.NRGBA{}, radiusCard, 10, func(gtx layout.Context) layout.Dimensions {
				return sideBySide(gtx, 14,
					tracked(w.th, 13, fg, title),
					textLabel(w.th, sizeText, fg, body).Layout,
				)
			})
		}
	}
	notice := ""
	if w.notice != "" && gtx.Now.Sub(w.noticeAt) < noticeFor {
		notice = w.notice
	}
	var ws []layout.Widget
	for _, b := range bannerSpecs(w.snap, notice) {
		bg, fg := w.pal.Yellow, w.pal.OnStatus
		switch b.kind {
		case bannerAlarm:
			bg, fg = w.pal.Accent, w.pal.OnAccent
		case bannerNotice:
			bg, fg = w.pal.SurfaceAlt, w.pal.Fg
		}
		ws = append(ws, banner(bg, fg, b.title, b.body))
	}
	if len(ws) == 0 {
		return layout.Dimensions{}
	}
	return layout.Inset{Bottom: 12}.Layout(gtx, func(gtx layout.Context) layout.Dimensions {
		return stacked(gtx, 8, ws...)
	})
}

// cell is one labelled telemetry value, weight wide.
func (w *window) cell(label, value string, c color.NRGBA) layout.FlexChild {
	return w.wideCell(1, label, value, c)
}

// twoLineCell is a labelled value with a smaller, muted second line.
func (w *window) twoLineCell(weight float32, label string, c color.NRGBA, value, second string) layout.FlexChild {
	return layout.Flexed(weight, func(gtx layout.Context) layout.Dimensions {
		return stacked(gtx, 4,
			tracked(w.th, sizeLabel, w.pal.Muted, label),
			oneLine(valueLabel(w.th, sizeValue, c, value)).Layout,
			oneLine(valueLabel(w.th, sizeLabel, w.pal.Muted, second)).Layout,
		)
	})
}

func (w *window) wideCell(weight float32, label, value string, c color.NRGBA) layout.FlexChild {
	return layout.Flexed(weight, func(gtx layout.Context) layout.Dimensions {
		return stacked(gtx, 4,
			tracked(w.th, sizeLabel, w.pal.Muted, label),
			oneLine(valueLabel(w.th, sizeValue, c, value)).Layout,
		)
	})
}

// telemetryStrip: the robot's state from the latest telemetry, and the
// mode controls.
func (w *window) telemetryStrip(gtx layout.Context) layout.Dimensions {
	snap := w.snap
	gtx.Constraints.Min.X = gtx.Constraints.Max.X
	return panel(gtx, w.pal.Surface, w.pal.Border, radiusPanel, 14, func(gtx layout.Context) layout.Dimensions {
		return stacked(gtx, 12,
			func(gtx layout.Context) layout.Dimensions {
				if !snap.HaveTelemetry {
					return textLabel(w.th, sizeText, w.pal.Muted, "No telemetry yet.").Layout(gtx)
				}
				t := snap.Telemetry
				c := w.pal.Fg
				if !snap.Fresh {
					c = w.pal.Muted
				}
				faultColour := c
				if len(snap.Faults) > 0 && snap.Fresh {
					faultColour = w.pal.AccentText
				}
				return layout.Flex{}.Layout(gtx,
					w.cell("Mode", bodyText(snap), c),
					w.cell("Gait", session.GaitName(t.Gait), c),
					w.cell("Output", outputText(t), c),
					w.cell("Supply", voltsText(t.VoltageMv), c),
					w.cell("Current", ampsText(t.CurrentMa), c),
					w.twoLineCell(1.6, "Battery", c, batteryText(t), batteryStateText(snap.Battery)),
					w.wideCell(1.6, "Source", sourceText(snap), c),
					w.twoLineCell(1.6, "Bridge", c, bridgeState(t), bridgeCounts(t)),
					layout.Flexed(2, func(gtx layout.Context) layout.Dimensions {
						return stacked(gtx, 4,
							tracked(w.th, sizeLabel, w.pal.Muted, "Faults"),
							wrapped(valueLabel(w.th, sizeValue, faultColour, faultsText(snap.Faults))),
						)
					}),
					w.twoLineCell(1.1, "Robot link", c, fmt.Sprintf("%d ok", t.ValidFrames), fmt.Sprintf("%d bad", t.DiscardedFrames)),
					w.twoLineCell(1.1, "Host link", w.pal.Fg, fmt.Sprintf("%d ok", snap.Stats.Valid), fmt.Sprintf("%d bad", snap.Stats.Discarded)),
				)
			},
			func(gtx layout.Context) layout.Dimensions {
				var ws []layout.Widget
				for i, m := range modeButtons {
					kind := kindNeutral
					if snap.Control && snap.Mode == m {
						kind = kindActive
					}
					ws = append(ws, w.button(&w.modes[i], kind, m.String()+" · "+string(modeKeys[i]), snap.ModesEnabled).width(96).Layout)
				}
				ws = append(ws, w.button(&w.clearFault, kindNeutral, "Clear fault · "+string(clearFaultKey), snap.ModesEnabled).width(116).Layout)
				ws = append(ws, layout.Spacer{Width: 8}.Layout)
				for i, g := range gestureButtons {
					kind := kindQuiet
					if snap.Gesture == g.id && snap.Fresh {
						kind = kindActive
					}
					ws = append(ws, w.button(&w.gestures[i], kind, g.label+" · "+string(gestureKeys[i]), snap.ModesEnabled).small().width(56).Layout)
				}
				state := "Observing: the app reports no controller. Take control to use these."
				if snap.Control {
					state = "In control: requesting " + snap.Mode.String() + ". " + driveText(snap)
				}
				if snap.HaveTelemetry && !snap.Fresh {
					ws = append(ws, w.staleMarker(snap))
				}
				ws = append(ws, textLabel(w.th, sizeText, w.pal.Muted, state).Layout)
				// The buttons flow onto a second line in a narrow window.
				return flow(gtx, 8, 8, ws...)
			},
			func(gtx layout.Context) layout.Dimensions {
				if !snap.Control {
					return layout.Dimensions{}
				}
				return w.keyHints(gtx)
			},
		)
	})
}

// bodyText is the body mode, with the gesture it is playing, or Stopped
// while the body is not running (its last mode is then not live).
func bodyText(snap session.Snapshot) string {
	if snap.Stopped {
		return "Stopped"
	}
	if snap.Body == session.BodyPerform && snap.Gesture != protocol.GestureNone {
		return "Perform: " + session.GestureName(snap.Gesture)
	}
	return snap.Body.String()
}

// driveText is what the app sends for walking while in control.
func driveText(snap session.Snapshot) string {
	return fmt.Sprintf("Sending %s, speed %d, height %d, %s stride.",
		session.GaitName(snap.Gait), snap.Speed, snap.Height, session.StrideName(snap.Stride))
}

// keyHint is one shortcut: its keys and what they do.
type keyHint struct {
	keys   []string
	action string
}

// keyHints are the shortcuts while in control. Space works in any state;
// the editing keys act only in Calibrate, which the editor's heading says
// whenever the robot is elsewhere.
var keyHints = []keyHint{
	{[]string{"Space"}, "e-stop"},
	{[]string{"1", "2", "3"}, "modes"},
	{[]string{"4", "…", "8"}, "gestures"},
	{[]string{"F"}, "clear fault"},
	{[]string{"W", "S"}, "walk, from Stand"},
	{[]string{"A", "D"}, "steer"},
	{[]string{"Q", "E"}, "step aside"},
	{[]string{"Z", "X"}, "speed"},
	{[]string{"C", "V"}, "height"},
	{[]string{"G"}, "gait"},
	{[]string{"T"}, "stride"},
	{[]string{"←", "→", "↑", "↓"}, "select"},
	{[]string{"=", "−"}, "nudge, Shift coarse"},
	{[]string{"R"}, "flip"},
}

// keyHints: the keyboard controls, as key caps and their actions, flowing
// onto further lines in a narrow window.
func (w *window) keyHints(gtx layout.Context) layout.Dimensions {
	ws := []layout.Widget{tracked(w.th, sizeLabel, w.pal.Muted, "Keys")}
	for _, h := range keyHints {
		parts := make([]layout.Widget, 0, len(h.keys)+1)
		for _, k := range h.keys {
			parts = append(parts, w.keyCap(k))
		}
		parts = append(parts, oneLine(textLabel(w.th, sizeText, w.pal.Fg, h.action)).Layout)
		ws = append(ws, sideBySideWidget(4, parts...))
	}
	return flow(gtx, 18, 6, ws...)
}

// keyCap is a key's name in an outlined cap.
func (w *window) keyCap(name string) layout.Widget {
	return func(gtx layout.Context) layout.Dimensions {
		m := op.Record(gtx.Ops)
		dims := layout.Inset{Top: 2, Bottom: 2, Left: 6, Right: 6}.Layout(gtx, valueLabel(w.th, sizeLabel, w.pal.Fg, name).Layout)
		call := m.Stop()
		r := image.Rectangle{Max: dims.Size}
		fill(gtx, r, gtx.Dp(4), w.pal.SurfaceAlt)
		outline(gtx, r, gtx.Dp(4), gtx.Dp(1), w.pal.Border)
		call.Add(gtx.Ops)
		return dims
	}
}

// staleMarker flags values that are not current.
func (w *window) staleMarker(snap session.Snapshot) layout.Widget {
	return func(gtx layout.Context) layout.Dimensions {
		m := op.Record(gtx.Ops)
		dims := layout.Inset{Top: 4, Bottom: 4, Left: 8, Right: 8}.Layout(gtx,
			tracked(w.th, sizeLabel, w.pal.OnStatus, "Not current · "+ageText(snap.TelemetryAge)))
		call := m.Stop()
		fill(gtx, image.Rectangle{Max: dims.Size}, gtx.Dp(unit.Dp(4)), w.pal.Yellow)
		call.Add(gtx.Ops)
		return dims
	}
}
