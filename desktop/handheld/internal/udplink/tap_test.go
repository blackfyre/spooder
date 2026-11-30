package udplink

import (
	"bytes"
	"context"
	"sync"
	"testing"
	"time"

	"github.com/blackfyre/spooder/desktop/internal/protocol"
)

type tapped struct {
	b  []byte
	at time.Time
}

// tapRecorder is a Tap that keeps copies of what it is told.
type tapRecorder struct {
	mu         sync.Mutex
	robot, out []tapped
}

func (r *tapRecorder) RobotFrame(b []byte, at time.Time) {
	r.mu.Lock()
	r.robot = append(r.robot, tapped{append([]byte(nil), b...), at})
	r.mu.Unlock()
}

func (r *tapRecorder) SentFrame(b []byte, at time.Time) {
	r.mu.Lock()
	r.out = append(r.out, tapped{append([]byte(nil), b...), at})
	r.mu.Unlock()
}

func (r *tapRecorder) sent() []tapped {
	r.mu.Lock()
	defer r.mu.Unlock()
	return append([]tapped(nil), r.out...)
}

// The tap gets each accepted datagram's bytes with its receive time, and
// nothing for a rejected one.
func TestTapReceivesAcceptedDatagrams(t *testing.T) {
	b := newListener(t)
	l, err := Dial(b.addr())
	if err != nil {
		t.Fatal(err)
	}
	defer l.Close()
	tap := &tapRecorder{}
	l.SetTap(tap)
	t0 := time.Now()
	tel := protocol.EncodeTelemetry(protocol.Telemetry{BodyMode: 2, VoltageMv: 7400}, 5)
	pose := protocol.EncodePose(protocol.Pose{}, 6)
	badCRC := append([]byte(nil), tel...)
	badCRC[len(badCRC)-1] ^= 0xFF
	l.datagram(tel, t0.Add(10*time.Millisecond))
	l.datagram(badCRC, t0.Add(20*time.Millisecond))
	l.datagram(append(append([]byte(nil), tel...), 0), t0.Add(30*time.Millisecond)) // a byte too many
	l.datagram(protocol.EncodeCommand(protocol.Command{}, 7), t0.Add(40*time.Millisecond))
	l.datagram(pose, t0.Add(50*time.Millisecond))
	if len(tap.robot) != 2 {
		t.Fatalf("tap got %d robot frames, want the 2 accepted", len(tap.robot))
	}
	for i, want := range []tapped{{tel, t0.Add(10 * time.Millisecond)}, {pose, t0.Add(50 * time.Millisecond)}} {
		if got := tap.robot[i]; !bytes.Equal(got.b, want.b) || !got.at.Equal(want.at) {
			t.Fatalf("robot frame %d: % x at %v, want % x at %v", i, got.b, got.at, want.b, want.at)
		}
	}
	if len(tap.out) != 0 {
		t.Fatal("sent frames tapped while receiving")
	}
}

// The tap gets every frame sent, as sent, with its send time; nothing for
// a held tick or a failed write.
func TestTapGetsSentFramesOnly(t *testing.T) {
	b := newListener(t)
	l, err := Dial(b.addr())
	if err != nil {
		t.Fatal(err)
	}
	tap := &tapRecorder{}
	l.SetTap(tap)
	ticks := 0
	ctx, cancel := context.WithCancel(context.Background())
	done := make(chan struct{})
	go func() {
		defer close(done)
		_ = l.Run(ctx, func(time.Time) (protocol.Command, Outcome) {
			ticks++
			switch {
			case ticks > 12:
				return protocol.Command{}, Stop
			case ticks%3 == 0:
				return protocol.Command{}, Hold
			}
			return protocol.Command{Mode: 2, Speed: uint8(ticks)}, Send
		})
	}()
	began := time.Now()
	got := b.collect(t, time.Now().Add(StartWait+600*time.Millisecond))
	<-done
	cancel()
	sent := tap.sent()
	if len(sent) != 8 || len(got) != 8 {
		t.Fatalf("tap got %d sent frames, the bridge %d; want 8 of 12 ticks (4 held)", len(sent), len(got))
	}
	for i := range sent {
		if !bytes.Equal(sent[i].b, got[i].bytes) {
			t.Fatalf("sent frame %d tapped as % x, the bridge got % x", i, sent[i].b, got[i].bytes)
		}
		if sent[i].at.Before(began) || sent[i].at.After(got[i].at) {
			t.Fatalf("sent frame %d at %v, outside its send", i, sent[i].at)
		}
	}

	// A failed write: the socket closed under the sender.
	_ = l.conn.Close()
	<-l.done
	l.send(func(time.Time) (protocol.Command, Outcome) { return protocol.Command{}, Send })
	if n := len(tap.sent()); n != 8 {
		t.Fatalf("a failed write was tapped (%d sent frames)", n)
	}
	if st := l.Status(time.Now()); st.SendErrors != 1 {
		t.Fatalf("send errors %d, want 1", st.SendErrors)
	}
}
