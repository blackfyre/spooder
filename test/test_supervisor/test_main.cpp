#include <unity.h>
#include "protection/supervisor.h"

using namespace protection;

static Supervisor sv;

static Result result(bool allowOutput, uint16_t faults, uint16_t newly = 0)
{
  Result r = {};
  r.allowOutput = allowOutput;
  r.forceSleep = faults != 0;
  r.faults = faults;
  r.newlyLatched = newly;
  return r;
}

static const Result SETTLING = result(false, NONE);
static const Result HEALTHY = result(true, NONE);

void setUp()
{
  sv = Supervisor();
}
void tearDown() {}

void test_boot_starts_body_once_supply_settles()
{
  Decision d = supervise(sv, SETTLING, RequestedMode::Stand, 0);
  TEST_ASSERT_FALSE(d.runBody);
  d = supervise(sv, HEALTHY, RequestedMode::Stand, 0);
  TEST_ASSERT_TRUE(d.startBody);
  TEST_ASSERT_TRUE(d.runBody);
  TEST_ASSERT_TRUE(d.mode == RequestedMode::Stand);
  d = supervise(sv, HEALTHY, RequestedMode::Stand, 0);
  TEST_ASSERT_FALSE(d.startBody);
  TEST_ASSERT_TRUE(d.runBody);
}

void test_fault_before_startup_needs_a_request_after_clear()
{
  // Overvoltage latches before the supply was ever accepted.
  supervise(sv, result(false, OVERVOLTAGE, OVERVOLTAGE), RequestedMode::Stand, 0);
  supervise(sv, result(false, OVERVOLTAGE), RequestedMode::Stand, 0);
  // Cleared and settled: still no movement without a new request.
  for (int i = 0; i < 10; i++)
  {
    Decision d = supervise(sv, HEALTHY, RequestedMode::Stand, 0);
    TEST_ASSERT_FALSE(d.runBody);
  }
  Decision d = supervise(sv, HEALTHY, RequestedMode::Stand, 1);
  TEST_ASSERT_TRUE(d.startBody);
}

void test_inhibiting_fault_stops_the_body()
{
  supervise(sv, HEALTHY, RequestedMode::Walk, 0);
  Decision d = supervise(sv, result(false, OVERCURRENT, OVERCURRENT), RequestedMode::Walk, 0);
  TEST_ASSERT_TRUE(d.stopBody);
  TEST_ASSERT_FALSE(d.runBody);
}

void test_clear_alone_does_not_restart()
{
  supervise(sv, HEALTHY, RequestedMode::Walk, 0);
  supervise(sv, result(false, OVERCURRENT, OVERCURRENT), RequestedMode::Walk, 0);
  supervise(sv, SETTLING, RequestedMode::Walk, 0); // cleared, supply settling
  for (int i = 0; i < 10; i++)
    TEST_ASSERT_FALSE(supervise(sv, HEALTHY, RequestedMode::Walk, 0).runBody);
}

void test_request_during_settling_restarts_once_allowed()
{
  supervise(sv, HEALTHY, RequestedMode::Walk, 0);
  supervise(sv, result(false, OVERCURRENT, OVERCURRENT), RequestedMode::Walk, 0);
  supervise(sv, SETTLING, RequestedMode::Walk, 0);
  supervise(sv, SETTLING, RequestedMode::Stand, 1); // request while still settling
  TEST_ASSERT_FALSE(supervise(sv, SETTLING, RequestedMode::Stand, 1).runBody);
  Decision d = supervise(sv, HEALTHY, RequestedMode::Stand, 1);
  TEST_ASSERT_TRUE(d.startBody);
  TEST_ASSERT_TRUE(d.mode == RequestedMode::Stand);
}

void test_sleep_request_does_not_restart_stopped_body()
{
  supervise(sv, HEALTHY, RequestedMode::Walk, 0);
  supervise(sv, result(false, OVERCURRENT, OVERCURRENT), RequestedMode::Walk, 0);
  supervise(sv, SETTLING, RequestedMode::Walk, 0);
  // Cleared and settled; the operator presses Sleep: a new request, but Sleep.
  for (int i = 0; i < 5; i++)
    TEST_ASSERT_FALSE(supervise(sv, HEALTHY, RequestedMode::Sleep, 1).runBody);
  // A later request to move does restart it.
  TEST_ASSERT_TRUE(supervise(sv, HEALTHY, RequestedMode::Stand, 2).startBody);
}

void test_sleep_at_boot_does_not_start_body()
{
  TEST_ASSERT_FALSE(supervise(sv, HEALTHY, RequestedMode::Sleep, 0).runBody);
  TEST_ASSERT_TRUE(supervise(sv, HEALTHY, RequestedMode::Stand, 1).startBody);
}

void test_sleep_only_fault_keeps_body_running_asleep()
{
  supervise(sv, HEALTHY, RequestedMode::Walk, 0);
  Decision d = supervise(sv, result(true, UNDERVOLTAGE, UNDERVOLTAGE), RequestedMode::Walk, 0);
  TEST_ASSERT_TRUE(d.runBody);
  TEST_ASSERT_FALSE(d.stopBody);
  TEST_ASSERT_TRUE(d.mode == RequestedMode::Sleep);
  d = supervise(sv, HEALTHY, RequestedMode::Walk, 0); // cleared, same request
  TEST_ASSERT_TRUE(d.mode == RequestedMode::Sleep);
  d = supervise(sv, HEALTHY, RequestedMode::Walk, 1); // new request
  TEST_ASSERT_TRUE(d.mode == RequestedMode::Walk);
  TEST_ASSERT_FALSE(d.startBody); // woke through Sleep, not restarted
}

// Design D1: NotStarted until the first start, even through a fault that
// latches and clears before it; Running; Stopped only from Running.
void test_run_state_follows_start_and_fault_stop()
{
  TEST_ASSERT_TRUE(sv.runState == RunState::NotStarted);
  supervise(sv, SETTLING, RequestedMode::Stand, 0);
  TEST_ASSERT_TRUE(sv.runState == RunState::NotStarted);
  // An output-inhibiting fault latches before the first start, then clears.
  supervise(sv, result(false, OVERVOLTAGE, OVERVOLTAGE), RequestedMode::Stand, 0);
  TEST_ASSERT_TRUE(sv.runState == RunState::NotStarted);
  supervise(sv, result(false, OVERVOLTAGE), RequestedMode::Stand, 0);
  TEST_ASSERT_TRUE(sv.runState == RunState::NotStarted);
  for (int i = 0; i < 5; i++)
    supervise(sv, HEALTHY, RequestedMode::Stand, 0);
  TEST_ASSERT_TRUE(sv.runState == RunState::NotStarted);
  // The first start.
  Decision d = supervise(sv, HEALTHY, RequestedMode::Stand, 1);
  TEST_ASSERT_TRUE(d.startBody);
  TEST_ASSERT_TRUE(sv.runState == RunState::Running);
  d = supervise(sv, HEALTHY, RequestedMode::Walk, 2);
  TEST_ASSERT_TRUE(sv.runState == RunState::Running);
  // An output-inhibiting fault stops it.
  d = supervise(sv, result(false, EMERGENCY_STOP, EMERGENCY_STOP), RequestedMode::Walk, 2);
  TEST_ASSERT_TRUE(d.stopBody);
  TEST_ASSERT_TRUE(sv.runState == RunState::Stopped);
  supervise(sv, SETTLING, RequestedMode::Walk, 2); // cleared, supply settling
  for (int i = 0; i < 5; i++)
    supervise(sv, HEALTHY, RequestedMode::Walk, 2); // no new request
  TEST_ASSERT_TRUE(sv.runState == RunState::Stopped);
  // The restart.
  d = supervise(sv, HEALTHY, RequestedMode::Walk, 3);
  TEST_ASSERT_TRUE(d.startBody);
  TEST_ASSERT_TRUE(sv.runState == RunState::Running);
}

void test_sleep_only_fault_keeps_run_state_running()
{
  supervise(sv, HEALTHY, RequestedMode::Walk, 0);
  supervise(sv, result(true, UNDERVOLTAGE, UNDERVOLTAGE), RequestedMode::Walk, 0);
  TEST_ASSERT_TRUE(sv.runState == RunState::Running);
}

// --- battery start gate -----------------------------------------------------

static void assertGateHoldsStart(StartGate gate)
{
  // From power-up: a fresh Walk request with output allowed does not start.
  for (uint32_t seq = 1; seq <= 5; seq++)
  {
    Decision d = supervise(sv, HEALTHY, RequestedMode::Walk, seq, gate);
    TEST_ASSERT_FALSE(d.startBody);
    TEST_ASSERT_FALSE(d.runBody);
    TEST_ASSERT_TRUE(sv.runState == RunState::NotStarted);
  }
}

void test_pending_gate_holds_the_start_from_power_up()
{
  assertGateHoldsStart(StartGate::Pending);
}

void test_refused_gate_holds_the_start_from_power_up()
{
  assertGateHoldsStart(StartGate::Refused);
}

static void stopAfterRunning()
{
  supervise(sv, HEALTHY, RequestedMode::Walk, 1);
  supervise(sv, result(false, OVERCURRENT, OVERCURRENT), RequestedMode::Walk, 1);
  supervise(sv, SETTLING, RequestedMode::Walk, 1); // cleared, settling
  TEST_ASSERT_TRUE(sv.runState == RunState::Stopped);
}

void test_gate_holds_a_restart_after_a_stop()
{
  const StartGate gates[] = {StartGate::Pending, StartGate::Refused};
  for (StartGate gate : gates)
  {
    sv = Supervisor();
    stopAfterRunning();
    for (uint32_t seq = 2; seq <= 6; seq++)
    {
      Decision d = supervise(sv, HEALTHY, RequestedMode::Walk, seq, gate);
      TEST_ASSERT_FALSE(d.startBody);
      TEST_ASSERT_TRUE(sv.runState == RunState::Stopped);
    }
  }
}

void test_gate_never_stops_a_running_body_or_changes_its_mode()
{
  const StartGate gates[] = {StartGate::Pending, StartGate::Refused};
  for (StartGate gate : gates)
  {
    sv = Supervisor();
    TEST_ASSERT_TRUE(supervise(sv, HEALTHY, RequestedMode::Walk, 1).startBody);
    for (int i = 0; i < 10; i++)
    {
      Decision d = supervise(sv, HEALTHY, RequestedMode::Walk, 1, gate);
      TEST_ASSERT_FALSE(d.stopBody);
      TEST_ASSERT_FALSE(d.startRefused);
      TEST_ASSERT_TRUE(d.runBody);
      TEST_ASSERT_TRUE(d.mode == RequestedMode::Walk);
    }
    Decision d = supervise(sv, HEALTHY, RequestedMode::Stand, 2, gate);
    TEST_ASSERT_TRUE(d.runBody);
    TEST_ASSERT_TRUE(d.mode == RequestedMode::Stand);
    TEST_ASSERT_FALSE(sv.gate.waiting);
    // Waking from a requested Sleep is not a start.
    supervise(sv, HEALTHY, RequestedMode::Sleep, 3, gate);
    d = supervise(sv, HEALTHY, RequestedMode::Stand, 4, gate);
    TEST_ASSERT_TRUE(d.runBody);
    TEST_ASSERT_FALSE(d.startBody);
    TEST_ASSERT_TRUE(d.mode == RequestedMode::Stand);
  }
}

void test_held_request_starts_once_a_pending_gate_opens()
{
  for (int i = 0; i < 50; i++)
    TEST_ASSERT_FALSE(supervise(sv, HEALTHY, RequestedMode::Walk, 1, StartGate::Pending).runBody);
  Decision d = supervise(sv, HEALTHY, RequestedMode::Walk, 1, StartGate::Open);
  TEST_ASSERT_TRUE(d.startBody);
  TEST_ASSERT_TRUE(d.mode == RequestedMode::Walk);
}

void test_held_request_after_a_refusal_does_not_start()
{
  Decision d = supervise(sv, HEALTHY, RequestedMode::Walk, 1, StartGate::Refused);
  TEST_ASSERT_TRUE(d.startRefused);
  TEST_ASSERT_FALSE(d.startBody);
  // The same request, repeated, while refused: no further refusal is armed.
  d = supervise(sv, HEALTHY, RequestedMode::Walk, 1, StartGate::Refused);
  TEST_ASSERT_FALSE(d.startRefused);
  // The pack is replaced: the held request does not start the body.
  for (int i = 0; i < 50; i++)
    TEST_ASSERT_FALSE(supervise(sv, HEALTHY, RequestedMode::Walk, 1, StartGate::Open).runBody);
  // A new request does.
  d = supervise(sv, HEALTHY, RequestedMode::Walk, 2, StartGate::Open);
  TEST_ASSERT_TRUE(d.startBody);
  TEST_ASSERT_TRUE(d.mode == RequestedMode::Walk);
}

void test_refused_gate_does_not_arm_while_output_is_off()
{
  // Settling holds the start, not the gate: the held request starts the body
  // once both allow it.
  for (int i = 0; i < 10; i++)
  {
    Decision d = supervise(sv, SETTLING, RequestedMode::Walk, 1, StartGate::Refused);
    TEST_ASSERT_FALSE(d.startRefused);
  }
  TEST_ASSERT_FALSE(sv.gate.waiting);
  TEST_ASSERT_TRUE(supervise(sv, HEALTHY, RequestedMode::Walk, 1, StartGate::Open).startBody);
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_boot_starts_body_once_supply_settles);
  RUN_TEST(test_fault_before_startup_needs_a_request_after_clear);
  RUN_TEST(test_inhibiting_fault_stops_the_body);
  RUN_TEST(test_clear_alone_does_not_restart);
  RUN_TEST(test_request_during_settling_restarts_once_allowed);
  RUN_TEST(test_sleep_request_does_not_restart_stopped_body);
  RUN_TEST(test_sleep_at_boot_does_not_start_body);
  RUN_TEST(test_sleep_only_fault_keeps_body_running_asleep);
  RUN_TEST(test_run_state_follows_start_and_fault_stop);
  RUN_TEST(test_sleep_only_fault_keeps_run_state_running);
  RUN_TEST(test_pending_gate_holds_the_start_from_power_up);
  RUN_TEST(test_refused_gate_holds_the_start_from_power_up);
  RUN_TEST(test_gate_holds_a_restart_after_a_stop);
  RUN_TEST(test_gate_never_stops_a_running_body_or_changes_its_mode);
  RUN_TEST(test_held_request_starts_once_a_pending_gate_opens);
  RUN_TEST(test_held_request_after_a_refusal_does_not_start);
  RUN_TEST(test_refused_gate_does_not_arm_while_output_is_off);
  return UNITY_END();
}
