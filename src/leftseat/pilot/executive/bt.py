"""Behavior-Tree engine for the LeftSeat POH Executive.

Pure cockpit-time execution (uses blackboard `sim_time_s` from `AvionicsSensorBus`,
never wall-clock time) so trees behave identically at 1x or 100x+ headless speed.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from collections.abc import Callable
from enum import Enum
from typing import Any


class Status(str, Enum):
    SUCCESS = "SUCCESS"
    FAILURE = "FAILURE"
    RUNNING = "RUNNING"


class BTNode(ABC):
    """Base class for all Behavior-Tree nodes."""

    def __init__(self, name: str) -> None:
        self.name = name
        self.last_status: Status | None = None

    @abstractmethod
    def tick(self, bb: Any) -> Status:
        """Advance node by one executive cycle."""

    def reset(self) -> None:
        """Clear any stateful progress in this subtree."""
        self.last_status = None

    def active_path(self) -> list[str]:
        """Return currently running/last-ticked node names for introspection."""
        return [self.name]


class Condition(BTNode):
    """Instantaneous boolean check over the blackboard."""

    def __init__(self, name: str, predicate: Callable[[Any], bool]) -> None:
        super().__init__(name)
        self._predicate = predicate

    def tick(self, bb: Any) -> Status:
        self.last_status = Status.SUCCESS if self._predicate(bb) else Status.FAILURE
        return self.last_status


class Action(BTNode):
    """Leaf action returning Status (or None, treated as SUCCESS)."""

    def __init__(
        self,
        name: str,
        fn: Callable[[Any], Status | None],
        on_reset: Callable[[], None] | None = None,
    ) -> None:
        super().__init__(name)
        self._fn = fn
        self._on_reset = on_reset

    def tick(self, bb: Any) -> Status:
        result = self._fn(bb)
        self.last_status = Status.SUCCESS if result is None else result
        return self.last_status

    def reset(self) -> None:
        super().reset()
        if self._on_reset is not None:
            self._on_reset()


class WaitDuration(BTNode):
    """Hold RUNNING for `duration_s` of cockpit chronometer time, then SUCCESS."""

    def __init__(self, name: str, duration_s: float) -> None:
        super().__init__(name)
        self.duration_s = duration_s
        self._start_t: float | None = None

    def tick(self, bb: Any) -> Status:
        now = bb.sensors.sim_time_s
        if self._start_t is None:
            self._start_t = now
        if now - self._start_t >= self.duration_s:
            self._start_t = None
            self.last_status = Status.SUCCESS
            return Status.SUCCESS
        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        self._start_t = None


class Sequence(BTNode):
    """Executes children in order until one fails or is running.

    memory=True (default): resumes at the RUNNING child (ideal for checklists).
    memory=False (reactive): re-evaluates from child 0 every tick (ideal for guards).
    """

    def __init__(
        self,
        name: str,
        children: list[BTNode],
        memory: bool = True,
    ) -> None:
        super().__init__(name)
        self.children = list(children)
        self.memory = memory
        self._idx = 0
        self._active_child: BTNode | None = None

    def tick(self, bb: Any) -> Status:
        start_idx = self._idx if self.memory else 0
        for i in range(start_idx, len(self.children)):
            child = self.children[i]
            self._active_child = child
            status = child.tick(bb)
            if status == Status.RUNNING:
                if self.memory:
                    self._idx = i
                self.last_status = Status.RUNNING
                return Status.RUNNING
            if status == Status.FAILURE:
                self._idx = 0
                if not self.memory:
                    for j in range(i + 1, len(self.children)):
                        self.children[j].reset()
                self.last_status = Status.FAILURE
                return Status.FAILURE
        self._idx = 0
        self.last_status = Status.SUCCESS
        return Status.SUCCESS

    def reset(self) -> None:
        super().reset()
        self._idx = 0
        self._active_child = None
        for child in self.children:
            child.reset()

    def active_path(self) -> list[str]:
        if self._active_child is not None:
            return [self.name, *self._active_child.active_path()]
        return [self.name]


class Selector(BTNode):
    """Tries children in order until one succeeds or is running (fallback)."""

    def __init__(
        self,
        name: str,
        children: list[BTNode],
        memory: bool = False,
    ) -> None:
        super().__init__(name)
        self.children = list(children)
        self.memory = memory
        self._idx = 0
        self._active_child: BTNode | None = None

    def tick(self, bb: Any) -> Status:
        start_idx = self._idx if self.memory else 0
        for i in range(start_idx, len(self.children)):
            child = self.children[i]
            self._active_child = child
            status = child.tick(bb)
            if status == Status.RUNNING:
                if self.memory:
                    self._idx = i
                # Reset any lower-priority children if reactive
                if not self.memory:
                    for j in range(i + 1, len(self.children)):
                        self.children[j].reset()
                self.last_status = Status.RUNNING
                return Status.RUNNING
            if status == Status.SUCCESS:
                self._idx = 0
                self.last_status = Status.SUCCESS
                return Status.SUCCESS
        self._idx = 0
        self.last_status = Status.FAILURE
        return Status.FAILURE

    def reset(self) -> None:
        super().reset()
        self._idx = 0
        self._active_child = None
        for child in self.children:
            child.reset()

    def active_path(self) -> list[str]:
        if self._active_child is not None:
            return [self.name, *self._active_child.active_path()]
        return [self.name]


class Parallel(BTNode):
    """Ticks all children every cycle; succeeds when >= success_threshold succeed."""

    def __init__(
        self,
        name: str,
        children: list[BTNode],
        success_threshold: int | None = None,
        failure_threshold: int = 1,
    ) -> None:
        super().__init__(name)
        self.children = list(children)
        self.success_threshold = (
            len(self.children) if success_threshold is None else success_threshold
        )
        self.failure_threshold = failure_threshold

    def tick(self, bb: Any) -> Status:
        successes = 0
        failures = 0
        for child in self.children:
            st = child.tick(bb)
            if st == Status.SUCCESS:
                successes += 1
            elif st == Status.FAILURE:
                failures += 1
        if failures >= self.failure_threshold:
            self.last_status = Status.FAILURE
            return Status.FAILURE
        if successes >= self.success_threshold:
            self.last_status = Status.SUCCESS
            return Status.SUCCESS
        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        for child in self.children:
            child.reset()


class Inverter(BTNode):
    """Flips SUCCESS <-> FAILURE; passes RUNNING through."""

    def __init__(self, name: str, child: BTNode) -> None:
        super().__init__(name)
        self.child = child

    def tick(self, bb: Any) -> Status:
        st = self.child.tick(bb)
        if st == Status.SUCCESS:
            self.last_status = Status.FAILURE
        elif st == Status.FAILURE:
            self.last_status = Status.SUCCESS
        else:
            self.last_status = Status.RUNNING
        return self.last_status

    def reset(self) -> None:
        super().reset()
        self.child.reset()

    def active_path(self) -> list[str]:
        return [self.name, *self.child.active_path()]


class Succeeder(BTNode):
    """Converts FAILURE to SUCCESS while passing RUNNING through."""

    def __init__(self, name: str, child: BTNode) -> None:
        super().__init__(name)
        self.child = child

    def tick(self, bb: Any) -> Status:
        st = self.child.tick(bb)
        self.last_status = Status.RUNNING if st == Status.RUNNING else Status.SUCCESS
        return self.last_status

    def reset(self) -> None:
        super().reset()
        self.child.reset()

    def active_path(self) -> list[str]:
        return [self.name, *self.child.active_path()]


class Timeout(BTNode):
    """Fails child if it remains RUNNING longer than `duration_s` of sim time."""

    def __init__(self, name: str, child: BTNode, duration_s: float) -> None:
        super().__init__(name)
        self.child = child
        self.duration_s = duration_s
        self._start_t: float | None = None

    def tick(self, bb: Any) -> Status:
        now = bb.sensors.sim_time_s
        if self._start_t is None:
            self._start_t = now
        st = self.child.tick(bb)
        if st != Status.RUNNING:
            self._start_t = None
            self.last_status = st
            return st
        if now - self._start_t >= self.duration_s:
            self.child.reset()
            self._start_t = None
            self.last_status = Status.FAILURE
            return Status.FAILURE
        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        self._start_t = None
        self.child.reset()

    def active_path(self) -> list[str]:
        return [self.name, *self.child.active_path()]


class Retry(BTNode):
    """Retries child on FAILURE up to `max_attempts` total tries."""

    def __init__(self, name: str, child: BTNode, max_attempts: int) -> None:
        super().__init__(name)
        self.child = child
        self.max_attempts = max(1, max_attempts)
        self._attempts = 0

    def tick(self, bb: Any) -> Status:
        st = self.child.tick(bb)
        if st == Status.SUCCESS:
            self._attempts = 0
            self.last_status = Status.SUCCESS
            return Status.SUCCESS
        if st == Status.RUNNING:
            self.last_status = Status.RUNNING
            return Status.RUNNING
        # FAILURE
        self._attempts += 1
        self.child.reset()
        if self._attempts >= self.max_attempts:
            self._attempts = 0
            self.last_status = Status.FAILURE
            return Status.FAILURE
        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        self._attempts = 0
        self.child.reset()

    def active_path(self) -> list[str]:
        return [self.name, *self.child.active_path()]
