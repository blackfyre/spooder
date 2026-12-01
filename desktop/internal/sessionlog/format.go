// Package sessionlog is the session log file format (openspec session-log),
// version 1: its constants, a writer and a reader. The handheld writes it
// (desktop/handheld/internal/recorder), the converter reads it
// (cmd/spooder-log), and the bridge writes the same bytes from C++
// (bridge-sd-log). Both are pinned by test/golden/session_log_common.txt;
// the handheld's whole log by test/golden/session_log_handheld.txt, the
// bridge's by test/golden/session_log_bridge.txt.
//
// All multi-byte integers are little-endian. Header:
//
//	0   "SPLG"
//	4   format version (1)
//	5   writer (1 handheld, 2 bridge)
//	6   the writer's link protocol version
//	7   flags (bit 0: the wall-clock start is known)
//	8   session counter, 32 bits
//	12  wall-clock start, ms since the Unix epoch, 64 bits (0 when unknown)
//	20  build identity length L (0..64)
//	21  build identity, L printable ASCII bytes
//	21+L CRC-16 (protocol.CRC16) over bytes 0..20+L
//
// Record:
//
//	0   kind
//	1   payload length N (0..1024), 16 bits
//	3   time, ms since the log's start, 32 bits
//	7   payload, N bytes
//	7+N CRC-16 over bytes 0..6+N
package sessionlog

import (
	"encoding/binary"
	"strconv"

	"github.com/blackfyre/spooder/desktop/internal/protocol"
)

// Magic opens every session log.
const Magic = "SPLG"

// Format constants.
const (
	FormatVersion    = 1
	MaxIdentity      = 64
	MaxPayload       = 1024
	RecordHeaderSize = 7 // kind, length, time
	RecordOverhead   = RecordHeaderSize + protocol.CRCSize
	MaxRecordSize    = RecordOverhead + MaxPayload
	headerFixedSize  = 21 // up to and including the identity length
	MinHeaderSize    = headerFixedSize + protocol.CRCSize
	MaxHeaderSize    = MinHeaderSize + MaxIdentity
)

// headerFlagWallClock is the header flag for a known wall-clock start.
const headerFlagWallClock = 1 << 0

// WriterID is the header's writer.
type WriterID uint8

const (
	WriterHandheld WriterID = 1
	WriterBridge   WriterID = 2
)

// String names the writer, or gives its number.
func (w WriterID) String() string {
	switch w {
	case WriterHandheld:
		return "handheld"
	case WriterBridge:
		return "bridge"
	}
	return "writer " + strconv.Itoa(int(w))
}

// Kind is a record's kind. Kinds are allocated only by the session-log
// capability, one meaning per number for every writer.
type Kind uint8

const (
	KindRobotFrame Kind = 1 // one link frame as received
	KindSentFrame  Kind = 2 // one link frame as sent
	KindQuality    Kind = 3 // the handheld's link quality
	KindEvent      Kind = 4 // an event code and its detail
	// KindBridgeLinkCounts is the bridge's decoder counts (bridge-sd-log).
	KindBridgeLinkCounts Kind = 6
)

// String names the kind as the fixtures do, or gives its number.
func (k Kind) String() string {
	switch k {
	case KindRobotFrame:
		return "robot_frame"
	case KindSentFrame:
		return "sent_frame"
	case KindQuality:
		return "quality"
	case KindEvent:
		return "event"
	case KindBridgeLinkCounts:
		return "bridge_link_counts"
	}
	return strconv.Itoa(int(k))
}

// EventCode is an event record's code. Codes 8 and 9 are every writer's,
// 1 to 7 and 10 to 127 the handheld's, 128 to 255 the bridge's.
type EventCode uint8

const (
	EventLeaveStarted    EventCode = 1  // Action
	EventLeaveEnded      EventCode = 2  // Action, Outcome
	EventResumed         EventCode = 3  // WallClockMs (0 when unknown)
	EventNetworkLost     EventCode = 4  // no detail
	EventNetworkRegained EventCode = 5  // no detail
	EventGestureAccepted EventCode = 6  // Gesture
	EventGestureRefused  EventCode = 7  // Gesture
	EventRecordsDropped  EventCode = 8  // Count
	EventLogEnd          EventCode = 9  // no detail
	EventSyncTimedOut    EventCode = 10 // WaitedMs
	// EventBridgeLogStarted is the first record of every bridge log
	// (bridge-sd-log): Mode, UptimeMs.
	EventBridgeLogStarted EventCode = 128
)

// String names the code as the fixtures do, or gives its number.
func (c EventCode) String() string {
	switch c {
	case EventLeaveStarted:
		return "leave_started"
	case EventLeaveEnded:
		return "leave_ended"
	case EventResumed:
		return "resumed"
	case EventNetworkLost:
		return "network_lost"
	case EventNetworkRegained:
		return "network_regained"
	case EventGestureAccepted:
		return "gesture_accepted"
	case EventGestureRefused:
		return "gesture_refused"
	case EventRecordsDropped:
		return "records_dropped"
	case EventLogEnd:
		return "log_end"
	case EventSyncTimedOut:
		return "sync_timed_out"
	case EventBridgeLogStarted:
		return "bridge_log_started"
	}
	return strconv.Itoa(int(c))
}

// eventPayloadSize is the payload length of a known event code (the code
// byte included), or -1 for an unknown code.
func eventPayloadSize(c EventCode) int {
	switch c {
	case EventNetworkLost, EventNetworkRegained, EventLogEnd:
		return 1
	case EventLeaveStarted, EventGestureAccepted, EventGestureRefused:
		return 2
	case EventLeaveEnded, EventSyncTimedOut:
		return 3
	case EventRecordsDropped:
		return 5
	case EventBridgeLogStarted:
		return 6
	case EventResumed:
		return 9
	}
	return -1
}

// LeaveAction is a leave's action.
type LeaveAction uint8

const (
	LeaveExit     LeaveAction = 1
	LeaveSuspend  LeaveAction = 2
	LeavePowerOff LeaveAction = 3
)

// String names the action as the fixtures do, or gives its number.
func (a LeaveAction) String() string {
	switch a {
	case LeaveExit:
		return "exit"
	case LeaveSuspend:
		return "suspend"
	case LeavePowerOff:
		return "power_off"
	}
	return strconv.Itoa(int(a))
}

// LeaveOutcome is how a leave ended.
type LeaveOutcome uint8

const (
	LeaveConfirmed LeaveOutcome = 1
	LeaveTimedOut  LeaveOutcome = 2
)

// String names the outcome as the fixtures do, or gives its number.
func (o LeaveOutcome) String() string {
	switch o {
	case LeaveConfirmed:
		return "confirmed"
	case LeaveTimedOut:
		return "timed_out"
	}
	return strconv.Itoa(int(o))
}

// BootMode is the bridge's boot mode in its log started event.
type BootMode uint8

const (
	BootWiFiDrive BootMode = 1
	BootSetup     BootMode = 2
)

// String names the mode as the fixtures do, or gives its number.
func (m BootMode) String() string {
	switch m {
	case BootWiFiDrive:
		return "wifi_drive"
	case BootSetup:
		return "setup"
	}
	return strconv.Itoa(int(m))
}

// Event is an event record's code and detail; only the detail of its Code
// is meaningful (see the EventCode constants).
type Event struct {
	Code        EventCode
	Action      LeaveAction
	Outcome     LeaveOutcome
	WallClockMs uint64
	Gesture     uint8
	Count       uint32
	WaitedMs    uint16
	Mode        BootMode // the bridge's boot mode
	UptimeMs    uint32   // the bridge's time since power-up
}

// BridgeLinkCountsPayloadSize is the bridge link counts payload's length.
const BridgeLinkCountsPayloadSize = 4 + 4

// BridgeLinkCounts is the bridge's link counts record: the frames its
// decoder accepted and rejected since the bridge started.
type BridgeLinkCounts struct {
	Accepted, Rejected uint32
}

// QualityPayloadSize is the handheld link quality payload's length.
const QualityPayloadSize = 6*4 + 4*2 + 1 + 1

// Quality flags.
const (
	qualityFlagSignalKnown = 1 << 0
	qualityFlagOffNetwork  = 1 << 1
)

// Quality is the handheld's link quality record: counts since the run
// started, robot frames received in the last whole second by type, and the
// WiFi signal.
type Quality struct {
	Sent, SendErrors, Invalid, Lost, Late, Dropped  uint32
	Telemetry, Pose, Diagnostics, CalibrationReport uint16
	SignalDbm                                       int8 // meaningful only with SignalKnown
	SignalKnown                                     bool
	OffNetwork                                      bool // wlan0 off the network the run started on
}

// Header is a log's header.
type Header struct {
	Writer          WriterID
	ProtocolVersion uint8
	Counter         uint32
	WallClockKnown  bool
	WallClockMs     uint64 // meaningful only with WallClockKnown; written as 0 otherwise
	Identity        string // printable ASCII, at most MaxIdentity bytes
}

var le = binary.LittleEndian

func printable(s string) bool {
	for i := 0; i < len(s); i++ {
		if s[i] < 0x20 || s[i] > 0x7E {
			return false
		}
	}
	return true
}
