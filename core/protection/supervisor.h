#ifndef SUPERVISOR_H
#define SUPERVISOR_H

// Decides each tick whether the body runs and which mode it is given, from
// protection's result and the operator's input.
//
// - A fault that inhibits output stops the body. Recovery is a restart through
//   the boot sequence (Initialise, then Stand), exactly like power-up.
// - The body (re)starts only when output is allowed, no fault is waiting for a
//   new operator request (see resume_gate), and the request is not Sleep:
//   starting drives the servos, so Sleep must never start a stopped body.
// - The battery start gate holds a start only: pending defers it (the held
//   request starts the body once the gate opens), refused arms the resume
//   gate, so only a new request starts the body afterwards. It never stops a
//   running body or changes the mode given to it.
// - Faults that only force Sleep keep the body running; it folds and wakes
//   through the normal Sleep path once a new request arrives.
// The run state is NotStarted from power-up until the body first starts
// (a fault before then leaves it NotStarted), Running while it runs, and
// Stopped from the tick an inhibiting fault stops it until it restarts.
// Hardware-free: compiled for the board and for host tests.
#include <stdint.h>
#include "movement/movement_command.h"
#include "protection/battery_guard.h"
#include "protection/protection.h"
#include "protection/resume_gate.h"

namespace protection
{

enum class RunState : uint8_t
{
  NotStarted, // from power-up until the body first starts
  Running,
  Stopped, // stopped by a fault that inhibits output, until it restarts
};

struct Supervisor
{
  ResumeGate gate = {};
  RunState runState = RunState::NotStarted;
};

struct Decision
{
  bool startBody;     // initialise the body (boot sequence) this tick
  bool stopBody;      // the body stopped this tick: switch servo output off
  bool runBody;       // step the body this tick (runState == Running)
  bool startRefused;  // the battery start gate refused a start this tick
  RequestedMode mode; // mode to give the body
};

Decision supervise(Supervisor &sv, const Result &prot, RequestedMode requested, uint32_t requestSeq,
                   StartGate startGate = StartGate::Open);

} // namespace protection

#endif // SUPERVISOR_H
