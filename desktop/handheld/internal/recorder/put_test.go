package recorder

import (
	"testing"
	"time"

	"github.com/blackfyre/spooder/desktop/internal/sessionlog"
)

// After drops, one free slot is not enough: the records dropped event is
// queued only together with the record that finds room, right before it.
func TestDroppedEventNeedsRoomForTheRecordToo(t *testing.T) {
	r := &Recorder{q: make(chan record, 3), status: Status{State: Recording}}
	at := func(ms int) *record {
		return &record{kind: sessionlog.KindEvent, at: time.Unix(0, 0).Add(time.Duration(ms) * time.Millisecond), event: sessionlog.Event{Code: sessionlog.EventNetworkLost}}
	}
	for ms := 1; ms <= 4; ms++ {
		r.put(at(ms)) // 1..3 queued, 4 dropped
	}
	<-r.q // the writer takes one: one slot free
	r.put(at(5))
	if r.dropped != 2 || len(r.q) != 2 {
		t.Fatalf("with one slot free: %d dropped, %d queued; want the record dropped too (2), 2 queued", r.dropped, len(r.q))
	}
	<-r.q // two slots free
	r.put(at(6))
	if r.dropped != 0 || len(r.q) != 3 {
		t.Fatalf("with two slots free: %d dropped, %d queued", r.dropped, len(r.q))
	}
	<-r.q // record 3
	ev, rec := <-r.q, <-r.q
	if ev.event.Code != sessionlog.EventRecordsDropped || ev.event.Count != 2 || !ev.at.Equal(rec.at) || rec.at.Sub(time.Unix(0, 0)) != 6*time.Millisecond {
		t.Fatalf("queued %+v then %+v; want records dropped (2) then the record at 6 ms", ev.event, rec)
	}
}
