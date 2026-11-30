package main

import (
	"testing"
	"time"

	"github.com/blackfyre/spooder/desktop/handheld/internal/app"
	"github.com/blackfyre/spooder/desktop/handheld/internal/feedback"
	"github.com/blackfyre/spooder/desktop/handheld/internal/recorder"
	"github.com/blackfyre/spooder/desktop/handheld/internal/settings"
	"github.com/blackfyre/spooder/desktop/handheld/internal/udplink"
	"github.com/blackfyre/spooder/desktop/internal/sessionlog"
)

// With no audio device, the detector still runs in the drive loop: a
// refused gesture reaches the observer (openspec change
// handheld-session-log, design D4).
func TestRefusedGestureObservedWithoutAudio(t *testing.T) {
	var seen []feedback.Detected
	s := newSound(nil, feedback.Setting{}, true, func(d feedback.Detected) { seen = append(seen, d) })
	t0 := time.Unix(1000, 0)
	sc := app.Screen{Robot: app.Robot{Have: true}}
	for ms := 0; ms <= 1000; ms += int(drawPeriod / time.Millisecond) {
		if ms == 100 {
			sc.Requested.GestureSeq, sc.Requested.Gesture = 1, 2
		}
		s.update(sc, t0.Add(time.Duration(ms)*time.Millisecond))
	}
	if len(seen) != 1 || seen[0].Event != feedback.GestureRefused || seen[0].Gesture != 2 {
		t.Fatalf("observed %+v, want gesture 2 refused", seen)
	}
	s.close() // no player: nothing to drain
}

// Gesture judgements reach the session log with their codes, whether the
// sound is on or off: an accepted gesture as gesture accepted, a refused
// one as gesture refused, each with the gesture requested and the time it
// was judged.
func TestGestureJudgementsLogged(t *testing.T) {
	for _, on := range []bool{true, false} {
		type logged struct {
			e  sessionlog.Event
			at time.Time
		}
		var got []logged
		s := newSound(nil, feedback.Setting{}, on, logGestures(func(e sessionlog.Event, at time.Time) { got = append(got, logged{e, at}) }))
		t0 := time.Unix(1000, 0)
		at := func(ms int) time.Time { return t0.Add(time.Duration(ms) * time.Millisecond) }
		sc := app.Screen{Robot: app.Robot{Have: true}}
		s.update(sc, at(0))
		sc.Requested.GestureSeq, sc.Requested.Gesture = 1, 3
		s.update(sc, at(20))
		sc.Robot.GestureID = 3 // telemetry reports it playing: accepted
		s.update(sc, at(120))
		sc.Robot.GestureID = 0
		sc.Requested.GestureSeq, sc.Requested.Gesture = 2, 5
		s.update(sc, at(3000))
		refusedAt := 3000 + int(feedback.RefusedAfter/time.Millisecond)
		s.update(sc, at(refusedAt)) // not playing 600 ms later: refused
		want := []logged{
			{sessionlog.Event{Code: sessionlog.EventGestureAccepted, Gesture: 3}, at(120)},
			{sessionlog.Event{Code: sessionlog.EventGestureRefused, Gesture: 5}, at(refusedAt)},
		}
		if len(got) != len(want) {
			t.Fatalf("sound on %v: logged %+v, want %+v", on, got, want)
		}
		for i := range want {
			if got[i].e != want[i].e || !got[i].at.Equal(want[i].at) {
				t.Fatalf("sound on %v: logged %+v, want %+v", on, got, want)
			}
		}
		s.close()
	}
}

// quietLink is an app.Link with nothing received.
type quietLink struct{}

func (quietLink) TakeEvents() []udplink.Event     { return nil }
func (quietLink) Status(time.Time) udplink.Status { return udplink.Status{} }
func (quietLink) Rebaseline()                     {}

// The settings screen and Select + B switch one choice, kept beside the
// binary (scenarios "Sound switched from the settings" and "One choice in
// two places"): off on the settings screen, the next run starts with the
// sound off and the drive screen shows it; Select + B switches it on again
// and the settings screen then shows it on; Select + B off shows off there
// after a restart.
func TestSoundOneChoiceInTwoPlaces(t *testing.T) {
	pak := t.TempDir()
	screen := func() *settings.Model {
		return settings.New(recorder.SettingIn(pak), feedback.SettingIn(pak), t.TempDir())
	}
	if !screen().SoundOn() {
		t.Fatal("sound off before it was switched")
	}
	if err := feedback.SettingIn(pak).Save(false); err != nil { // what the settings screen's sound row does
		t.Fatal(err)
	}
	now := time.Unix(1000, 0)
	a := app.New(quietLink{}, nil, nil, nil)
	s := startSoundWith(a, pak, nil)
	sc := a.Screen(now)
	if sc.SoundOn || s.on {
		t.Fatal("switched off on the settings screen, the run starts with the sound on")
	}
	sc.SoundOn = true // Select + B
	s.update(sc, now)
	if !screen().SoundOn() {
		t.Fatal("Select + B on: the settings screen shows the sound off")
	}
	sc.SoundOn = false // Select + B again
	s.update(sc, now.Add(time.Second))
	s.close()
	if screen().SoundOn() || startSoundWith(app.New(quietLink{}, nil, nil, nil), pak, nil).on {
		t.Fatal("Select + B off: the settings screen or the next run shows the sound on")
	}
}
