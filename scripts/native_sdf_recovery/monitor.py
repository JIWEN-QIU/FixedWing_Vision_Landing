"""Bounded, read-only observation coordination for one live recovery run.

This module deliberately owns no process, MAVLink, ROS, Gazebo, or filesystem
handles.  A live adapter supplies small readiness and trace callbacks, while
the Conductor remains responsible for acting on the returned terminal outcome
(for example, requesting HOLD and deciding whether a disarm is safe).
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from time import monotonic, sleep
from typing import Callable, Optional, Tuple


class ObservationSource(str, Enum):
    """The independent evidence sources required for a live observation."""

    ULOG = "ulog"
    GAZEBO = "gazebo"


class FlightState(str, Enum):
    """A conservative reconciliation of the latest source observations."""

    LANDED = "landed"
    AIRBORNE = "airborne"
    UNKNOWN = "unknown"


class ObservationTermination(str, Enum):
    """Why the coordinator returned control to the Conductor."""

    SAFETY_TRIGGER = "safety_trigger"
    COMPLETE = "complete"
    TIMEOUT = "timeout"
    CALLBACK_ERROR = "callback_error"


@dataclass(frozen=True)
class ReadinessObservation:
    """A read-only source readiness sample.

    ``landed`` is optional because an endpoint may be ready before it can
    report vehicle state.  A safety trigger is terminal even if ``ready`` is
    false.
    """

    ready: bool
    safety_triggered: bool = False
    reason: str = ""
    landed: Optional[bool] = None


@dataclass(frozen=True)
class TraceObservation:
    """A read-only trace sample supplied by one evidence adapter."""

    complete: bool = False
    safety_triggered: bool = False
    reason: str = ""
    landed: Optional[bool] = None
    events: Tuple[object, ...] = ()


@dataclass(frozen=True)
class ObservationOutcome:
    """Terminal handoff from read-only observation to Conductor safety logic.

    ``safe_to_disarm`` is intentionally stricter than a single source report:
    it is true only when both sources explicitly report landed.  Conductor can
    therefore pass it directly as the ``landed`` argument to ``terminalize``.
    """

    termination: ObservationTermination
    reason: str
    polls: int
    trigger_source: Optional[ObservationSource]
    flight_state: FlightState
    ulog_ready: bool
    gazebo_ready: bool
    ulog_trace: Tuple[object, ...]
    gazebo_trace: Tuple[object, ...]

    @property
    def landed(self) -> bool:
        return self.flight_state is FlightState.LANDED

    @property
    def airborne(self) -> bool:
        return self.flight_state is FlightState.AIRBORNE

    @property
    def safe_to_disarm(self) -> bool:
        return self.landed

    @property
    def requires_terminalization(self) -> bool:
        return self.termination in {
            ObservationTermination.SAFETY_TRIGGER,
            ObservationTermination.TIMEOUT,
            ObservationTermination.CALLBACK_ERROR,
        }


ReadinessCallback = Callable[[], ReadinessObservation]
TraceCallback = Callable[[], TraceObservation]


class ObservationMonitor:
    """Poll independently supplied read-only callbacks for at most ``max_polls``.

    The monitor never sleeps, launches, signals, controls, or persists data;
    bounded polling is deterministic under fakes.  It returns immediately when
    either source reports a safety trigger, leaving all physical actions to the
    caller that owns the Conductor.
    """

    def __init__(
        self,
        *,
        ulog_readiness: ReadinessCallback,
        gazebo_readiness: ReadinessCallback,
        ulog_trace: TraceCallback,
        gazebo_trace: TraceCallback,
        max_polls: int,
        poll_interval_seconds: float = 0.0,
        sleeper: Callable[[float], None] = sleep,
        passive_telemetry_poll: Callable[[float], TraceObservation] | None = None,
        max_wall_seconds: float | None = None,
        clock: Callable[[], float] = monotonic,
    ) -> None:
        if max_polls <= 0 or poll_interval_seconds < 0 or (max_wall_seconds is not None and max_wall_seconds <= 0):
            raise ValueError("max_polls must be positive and poll interval cannot be negative")
        self._ulog_readiness = ulog_readiness
        self._gazebo_readiness = gazebo_readiness
        self._ulog_trace = ulog_trace
        self._gazebo_trace = gazebo_trace
        self._max_polls = max_polls
        self._poll_interval_seconds = poll_interval_seconds
        self._sleeper = sleeper
        self._passive_telemetry_poll = passive_telemetry_poll
        self._max_wall_seconds, self._clock = max_wall_seconds, clock

    def observe(self) -> ObservationOutcome:
        """Collect evidence until safety, normal completion, or the poll bound."""
        ulog_ready = gazebo_ready = False
        ulog_events: Tuple[object, ...] = ()
        gazebo_events: Tuple[object, ...] = ()
        landed = {ObservationSource.ULOG: None, ObservationSource.GAZEBO: None}
        deadline = self._clock() + self._max_wall_seconds if self._max_wall_seconds is not None else None

        for poll in range(1, self._max_polls + 1):
            remaining = float("inf") if deadline is None else deadline - self._clock()
            if remaining <= 0:
                if ulog_ready and gazebo_ready and gazebo_events:
                    return self._with_state(
                        ObservationOutcome(ObservationTermination.COMPLETE, "authorized monotonic observation window completed", poll - 1, None, FlightState.UNKNOWN, ulog_ready, gazebo_ready, (), ()),
                        poll - 1, ulog_ready, gazebo_ready, ulog_events, gazebo_events, landed,
                    )
                return self._with_state(
                    ObservationOutcome(ObservationTermination.TIMEOUT, "monotonic observation deadline reached", poll - 1, None, FlightState.UNKNOWN, ulog_ready, gazebo_ready, (), ()),
                    poll - 1, ulog_ready, gazebo_ready, ulog_events, gazebo_events, landed,
                )
            if self._passive_telemetry_poll is not None:
                telemetry = self._read(lambda: self._passive_telemetry_poll(remaining), ObservationSource.ULOG, TraceObservation)
                if isinstance(telemetry, ObservationOutcome):
                    return self._with_state(telemetry, poll, ulog_ready, gazebo_ready, ulog_events, gazebo_events, landed)
                outcome = self._safety_outcome(telemetry, ObservationSource.ULOG, poll)
                if outcome is not None:
                    return self._with_state(outcome, poll, ulog_ready, gazebo_ready, ulog_events, gazebo_events, landed)
            readiness = self._read(self._ulog_readiness, ObservationSource.ULOG, ReadinessObservation)
            if isinstance(readiness, ObservationOutcome):
                return self._with_state(readiness, poll, ulog_ready, gazebo_ready, ulog_events, gazebo_events, landed)
            ulog_ready = readiness.ready
            landed[ObservationSource.ULOG] = readiness.landed
            outcome = self._safety_outcome(readiness, ObservationSource.ULOG, poll)
            if outcome is not None:
                return self._with_state(outcome, poll, ulog_ready, gazebo_ready, ulog_events, gazebo_events, landed)

            readiness = self._read(self._gazebo_readiness, ObservationSource.GAZEBO, ReadinessObservation)
            if isinstance(readiness, ObservationOutcome):
                return self._with_state(readiness, poll, ulog_ready, gazebo_ready, ulog_events, gazebo_events, landed)
            gazebo_ready = readiness.ready
            landed[ObservationSource.GAZEBO] = readiness.landed
            outcome = self._safety_outcome(readiness, ObservationSource.GAZEBO, poll)
            if outcome is not None:
                return self._with_state(outcome, poll, ulog_ready, gazebo_ready, ulog_events, gazebo_events, landed)

            ulog_trace = TraceObservation()
            if ulog_ready:
                ulog_trace = self._read(self._ulog_trace, ObservationSource.ULOG, TraceObservation)
                if isinstance(ulog_trace, ObservationOutcome):
                    return self._with_state(ulog_trace, poll, ulog_ready, gazebo_ready, ulog_events, gazebo_events, landed)
                ulog_events += ulog_trace.events
                landed[ObservationSource.ULOG] = ulog_trace.landed if ulog_trace.landed is not None else landed[ObservationSource.ULOG]
                outcome = self._safety_outcome(ulog_trace, ObservationSource.ULOG, poll)
                if outcome is not None:
                    return self._with_state(outcome, poll, ulog_ready, gazebo_ready, ulog_events, gazebo_events, landed)

            gazebo_trace = TraceObservation()
            if gazebo_ready:
                gazebo_trace = self._read(self._gazebo_trace, ObservationSource.GAZEBO, TraceObservation)
                if isinstance(gazebo_trace, ObservationOutcome):
                    return self._with_state(gazebo_trace, poll, ulog_ready, gazebo_ready, ulog_events, gazebo_events, landed)
                gazebo_events += gazebo_trace.events
                landed[ObservationSource.GAZEBO] = gazebo_trace.landed if gazebo_trace.landed is not None else landed[ObservationSource.GAZEBO]
                outcome = self._safety_outcome(gazebo_trace, ObservationSource.GAZEBO, poll)
                if outcome is not None:
                    return self._with_state(outcome, poll, ulog_ready, gazebo_ready, ulog_events, gazebo_events, landed)

            # Gazebo's passive trajectory provides the live liftoff completion
            # witness.  The conductor still rejects the run if post-stop
            # dual-source finalization or calibration fails.
            if gazebo_ready and gazebo_trace.complete:
                return self._with_state(
                    ObservationOutcome(ObservationTermination.COMPLETE, "Gazebo liftoff witness completed; post-stop dual-source finalization required", poll, None, FlightState.UNKNOWN, ulog_ready, gazebo_ready, (), ()),
                    poll, ulog_ready, gazebo_ready, ulog_events, gazebo_events, landed,
                )
            if poll < self._max_polls and self._poll_interval_seconds:
                sleep_seconds = self._poll_interval_seconds if deadline is None else min(self._poll_interval_seconds, max(0.0, deadline - self._clock()))
                if sleep_seconds:
                    self._sleeper(sleep_seconds)

        return self._with_state(
            ObservationOutcome(
                ObservationTermination.COMPLETE if ulog_ready and gazebo_ready and gazebo_events else ObservationTermination.TIMEOUT,
                "authorized observation poll window completed" if ulog_ready and gazebo_ready and gazebo_events else "observation poll bound reached",
                self._max_polls, None, FlightState.UNKNOWN, ulog_ready, gazebo_ready, (), (),
            ),
            self._max_polls, ulog_ready, gazebo_ready, ulog_events, gazebo_events, landed,
        )

    @staticmethod
    def _read(callback: Callable[[], object], source: ObservationSource, expected_type: type) -> object:
        try:
            sample = callback()
            if not isinstance(sample, expected_type):
                raise TypeError("expected %s" % expected_type.__name__)
            return sample
        except Exception as error:  # Adapter failures must terminalize fail-closed.
            return ObservationOutcome(
                ObservationTermination.CALLBACK_ERROR,
                "%s callback failed: %s" % (source.value, error),
                0,
                source,
                FlightState.UNKNOWN,
                False,
                False,
                (),
                (),
            )

    @staticmethod
    def _safety_outcome(sample: object, source: ObservationSource, poll: int) -> Optional[ObservationOutcome]:
        if getattr(sample, "safety_triggered", False):
            return ObservationOutcome(
                ObservationTermination.SAFETY_TRIGGER,
                getattr(sample, "reason", "") or "%s safety trigger" % source.value,
                poll,
                source,
                FlightState.UNKNOWN,
                False,
                False,
                (),
                (),
            )
        return None

    @staticmethod
    def _flight_state(landed: dict[ObservationSource, Optional[bool]]) -> FlightState:
        reports = tuple(landed.values())
        if reports == (True, True):
            return FlightState.LANDED
        if False in reports:
            return FlightState.AIRBORNE
        return FlightState.UNKNOWN

    def _with_state(
        self,
        outcome: ObservationOutcome,
        poll: int,
        ulog_ready: bool,
        gazebo_ready: bool,
        ulog_events: Tuple[object, ...],
        gazebo_events: Tuple[object, ...],
        landed: dict[ObservationSource, Optional[bool]],
    ) -> ObservationOutcome:
        return ObservationOutcome(
            outcome.termination,
            outcome.reason,
            poll,
            outcome.trigger_source,
            self._flight_state(landed),
            ulog_ready,
            gazebo_ready,
            ulog_events,
            gazebo_events,
        )
