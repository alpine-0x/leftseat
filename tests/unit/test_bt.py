"""Unit tests for the LeftSeat Behavior-Tree engine."""

from __future__ import annotations

from leftseat.pilot.executive.blackboard import PilotBlackboard
from leftseat.pilot.executive.bt import (
    Action,
    Condition,
    Inverter,
    Parallel,
    Retry,
    Selector,
    Sequence,
    Status,
    Succeeder,
    Timeout,
    WaitDuration,
)


def test_sequence_memory_resumes_running_child_without_rerunning_prior_steps() -> None:
    bb = PilotBlackboard()
    calls: list[str] = []

    def step1(_bb: PilotBlackboard) -> Status:
        calls.append("step1")
        return Status.SUCCESS

    seq = Sequence(
        "Checklist",
        [
            Action("Step1", step1),
            WaitDuration("Wait2s", 2.0),
            Action("Step3", lambda _b: (calls.append("step3"), Status.SUCCESS)[1]),
        ],
        memory=True,
    )

    bb.sensors.sim_time_s = 0.0
    assert seq.tick(bb) == Status.RUNNING
    assert seq.active_path() == ["Checklist", "Wait2s"]
    bb.sensors.sim_time_s = 1.0
    assert seq.tick(bb) == Status.RUNNING
    bb.sensors.sim_time_s = 2.1
    assert seq.tick(bb) == Status.SUCCESS
    assert calls == ["step1", "step3"]


def test_reactive_sequence_rechecks_guard_and_resets_child() -> None:
    bb = PilotBlackboard()
    guard_ok = True
    seq = Sequence(
        "GuardedWait",
        [
            Condition("Guard", lambda _b: guard_ok),
            WaitDuration("Hold5s", 5.0),
        ],
        memory=False,
    )
    bb.sensors.sim_time_s = 0.0
    assert seq.tick(bb) == Status.RUNNING
    bb.sensors.sim_time_s = 3.0
    guard_ok = False
    assert seq.tick(bb) == Status.FAILURE

    # Guard returns -> WaitDuration must have been reset (needs full 5s from t=4.0)
    guard_ok = True
    bb.sensors.sim_time_s = 4.0
    assert seq.tick(bb) == Status.RUNNING
    bb.sensors.sim_time_s = 6.0
    assert seq.tick(bb) == Status.RUNNING
    bb.sensors.sim_time_s = 9.1
    assert seq.tick(bb) == Status.SUCCESS


def test_selector_timeout_retry_and_decorators() -> None:
    bb = PilotBlackboard()
    attempts = 0

    def flaky(_b: PilotBlackboard) -> Status:
        nonlocal attempts
        attempts += 1
        return Status.SUCCESS if attempts >= 3 else Status.FAILURE

    tree = Retry("Retry3", Action("Flaky", flaky), max_attempts=3)
    assert tree.tick(bb) == Status.RUNNING
    assert tree.tick(bb) == Status.RUNNING
    assert tree.tick(bb) == Status.SUCCESS

    timed = Timeout("Timeout2s", WaitDuration("Wait10s", 10.0), duration_s=2.0)
    bb.sensors.sim_time_s = 10.0
    assert timed.tick(bb) == Status.RUNNING
    bb.sensors.sim_time_s = 12.1
    assert timed.tick(bb) == Status.FAILURE

    fb = Selector(
        "Fallback",
        [
            Inverter("InvertSuccess", Condition("TrueCond", lambda _b: True)),
            Succeeder("AlwaysOk", Condition("FalseCond", lambda _b: False)),
        ],
    )
    assert fb.tick(bb) == Status.SUCCESS

    par = Parallel(
        "Par",
        [
            Condition("C1", lambda _b: True),
            WaitDuration("W1", 1.0),
        ],
        success_threshold=2,
    )
    bb.sensors.sim_time_s = 20.0
    assert par.tick(bb) == Status.RUNNING
    bb.sensors.sim_time_s = 21.1
    assert par.tick(bb) == Status.SUCCESS
