package main

import (
	"testing"
	"time"

	"github.com/blackfyre/spooder/desktop/handheld/internal/app"
	"github.com/blackfyre/spooder/desktop/handheld/internal/feedback"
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
