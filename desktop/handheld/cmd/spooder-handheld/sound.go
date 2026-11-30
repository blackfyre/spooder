package main

import (
	"encoding/binary"
	"fmt"
	"os"
	"time"

	"github.com/veandco/go-sdl2/sdl"

	"github.com/blackfyre/spooder/desktop/handheld/internal/app"
	"github.com/blackfyre/spooder/desktop/handheld/internal/feedback"
	"github.com/blackfyre/spooder/desktop/internal/sessionlog"
)

// sdlPlayer plays the feedback tones on one SDL audio device (gabagool
// initialises SDL's audio): 16-bit mono at feedback.SampleRate, a new tone
// replacing what is still queued.
type sdlPlayer struct{ dev sdl.AudioDeviceID }

func openPlayer() (*sdlPlayer, error) {
	want := sdl.AudioSpec{Freq: feedback.SampleRate, Format: sdl.AUDIO_S16SYS, Channels: 1, Samples: 1024}
	dev, err := sdl.OpenAudioDevice("", false, &want, nil, 0)
	if err != nil {
		return nil, fmt.Errorf("audio: %w", err)
	}
	sdl.PauseAudioDevice(dev, false)
	return &sdlPlayer{dev: dev}, nil
}

func (p *sdlPlayer) Play(pcm []int16) error {
	b := make([]byte, 2*len(pcm))
	for i, v := range pcm {
		binary.NativeEndian.PutUint16(b[2*i:], uint16(v))
	}
	sdl.ClearQueuedAudio(p.dev)
	return sdl.QueueAudio(p.dev, b)
}

func (p *sdlPlayer) close() { sdl.CloseAudioDevice(p.dev) }

// sound is the pak's sound feedback (design D4 of handheld-observations):
// the feedback over the SDL player, and the Select + B toggle kept between
// runs beside the binary. Without an audio device the pak drives silently,
// but the detector still runs, so the session log has every gesture
// judgement (handheld-session-log, design D4).
type sound struct {
	fb      *feedback.Feedback
	player  *sdlPlayer
	setting feedback.Setting
	on      bool
}

// startSound opens the audio device, sets a's toggle from the setting kept
// in pakDir (the binary's folder, the one the settings screen switches;
// "" for none: sound on, not kept), and logs the gesture judgements to a's
// session log.
func startSound(a *app.App, pakDir string) *sound {
	p, err := openPlayer()
	if err != nil {
		fmt.Fprintln(os.Stderr, "spooder-handheld: no sound:", err)
		p = nil
	}
	return startSoundWith(a, pakDir, p)
}

// startSoundWith is startSound with the player given (nil: no audio).
func startSoundWith(a *app.App, pakDir string, p *sdlPlayer) *sound {
	var setting feedback.Setting
	on := true
	if pakDir != "" {
		setting = feedback.SettingIn(pakDir)
		on = setting.On()
	}
	a.SetSoundOn(on)
	return newSound(p, setting, on, logGestures(a.Record))
}

// newSound is the feedback over p, nil for no audio device, with observe
// told of every event detected.
func newSound(p *sdlPlayer, setting feedback.Setting, on bool, observe func(feedback.Detected)) *sound {
	var player feedback.Player
	if p != nil {
		player = p
	}
	s := &sound{player: p, setting: setting, on: on, fb: feedback.New(player)}
	s.fb.Observe(observe)
	return s
}

// logGestures hands each gesture accepted or refused, as detected, to
// record (the app's session log).
func logGestures(record func(sessionlog.Event, time.Time)) func(feedback.Detected) {
	return func(d feedback.Detected) {
		switch d.Event {
		case feedback.GestureAccepted:
			record(sessionlog.Event{Code: sessionlog.EventGestureAccepted, Gesture: d.Gesture}, d.At)
		case feedback.GestureRefused:
			record(sessionlog.Event{Code: sessionlog.EventGestureRefused, Gesture: d.Gesture}, d.At)
		}
	}
}

// update plays what sc shows happened, and keeps a changed toggle.
func (s *sound) update(sc app.Screen, now time.Time) {
	if sc.SoundOn != s.on {
		s.on = sc.SoundOn
		if s.setting.File != "" {
			if err := s.setting.Save(s.on); err != nil {
				fmt.Fprintln(os.Stderr, "spooder-handheld: sound setting:", err)
			}
		}
	}
	if _, err := s.fb.Update(feedback.FromScreen(sc, now), s.on); err != nil {
		fmt.Fprintln(os.Stderr, "spooder-handheld: sound:", err)
	}
}

// drainWait is the longest close waits for a queued tone (the leave's) to
// finish.
const drainWait = 500 * time.Millisecond

func (s *sound) close() {
	if s.player == nil {
		return
	}
	for end := time.Now().Add(drainWait); sdl.GetQueuedAudioSize(s.player.dev) > 0 && time.Now().Before(end); {
		sdl.Delay(10)
	}
	s.player.close()
}
