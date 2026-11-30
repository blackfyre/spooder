package recorder

import "time"

// Clock is the recorder's time: the log's start and the 2 s flush.
type Clock interface {
	Now() time.Time
	// NewTicker ticks every d; stop stops it.
	NewTicker(d time.Duration) (c <-chan time.Time, stop func())
}

// RealClock is the running system's clock.
type RealClock struct{}

// Now is time.Now, with its monotonic reading.
func (RealClock) Now() time.Time { return time.Now() }

// NewTicker is a time.Ticker.
func (RealClock) NewTicker(d time.Duration) (<-chan time.Time, func()) {
	t := time.NewTicker(d)
	return t.C, t.Stop
}

// wallClockSince is the earliest wall-clock time taken as set: the TrimUI
// has no battery-backed clock guarantee under NextUI, and an unset clock
// reads 1970 or a build date (design D1).
var wallClockSince = time.Date(2025, 1, 1, 0, 0, 0, 0, time.UTC)

// WallClock is t in milliseconds since the Unix epoch and true when the
// device's clock looks set, else 0 and false.
func WallClock(t time.Time) (uint64, bool) {
	if t.Before(wallClockSince) {
		return 0, false
	}
	return uint64(t.UnixMilli()), true
}
