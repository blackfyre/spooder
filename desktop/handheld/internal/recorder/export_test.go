package recorder

// Queued is the records waiting in r's queue.
func Queued(r *Recorder) int { return len(r.q) }
