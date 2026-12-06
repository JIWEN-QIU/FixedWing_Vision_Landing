#!/usr/bin/env python3
"""Pure, fail-closed transmit gate for the Phase 5 landing heading chain.

Why this module exists (hazard H1, not a performance or noise measure)
--------------------------------------------------------------------
PX4's ``GroundAlignment::acceptRequest()`` pins the FIRST sender's session id
and rejects every request that arrives from a different session; a rejected
request drives ``GroundAlignment::update()`` into
``abort(REASON_REQUEST_INVALID)``.  The Phase 5 bridge generates its own random
sender session id (it cannot share Phase 3's, and it must not: two processes
sending one session id would fight over the sequence window).  Therefore a
Phase 5 ``GROUND_ALIGNMENT_REQUEST`` that reaches PX4 while Phase 3 alignment
can still accept a request would ABORT Phase 3's alignment.

``GroundAlignment`` only stops accepting once it reaches
``State::ThrottleRamp``, which is exactly when PX4 reports
``handoff_eligible == true`` in its ``GROUND_ALIGNMENT_STATUS``.  So the Phase 5
chain may be fully prepared (nodes running, model warm, guidance computed) but
its heading evidence must be withheld from the Phase 5 bridge until the Phase 3
handoff has actually been observed.  This module is that withholding decision.

Why the Phase 3 status alone cannot decide it
--------------------------------------------
The Phase 3 bridge caches the last PX4 status and republishes it on a timer.
Once the handoff completes, every field it publishes is frozen - the reason
string, the sequence, the eligibility, the nonce - so the bytes on the topic are
identical from one cycle to the next.  Measuring freshness from the *local
receipt time* of that topic therefore proves only that the publisher is alive,
not that PX4 is: a re-delivered frozen payload re-arms the age bound forever, and
a handoff that ended an hour and a reboot ago can be replayed into a fresh
"observation".  The Phase 3 status JSON carries no PX4 publication stamp or
counter with which to tell the two apart, and the Phase 3 path is frozen, so no
rule built only on that topic can close the hole.

The replay-proof signal lives on the Phase 5 side instead: the Phase 5 transport
stamps its status at the moment a real PX4 frame is parsed and never on a
re-serve of its cache, so ``now - received_monotonic_sec`` grows monotonically
while PX4 is silent.  The Phase 5 bridge publishes that age.  Replaying the Phase
3 topic cannot move it, so the gate requires both.

It is deliberately ROS-free and transport-free so the whole transmit policy is
executable, and exhaustively testable, on a host with no ROS runtime.  It reads
exactly two keys out of the Phase 3 bridge's status JSON - the real key names
published by ``GroundAlignmentBridge.status_observation()`` in
``ros_ws/src/px4_interface/scripts/ground_alignment_bridge.py``:

* ``px4_handoff_eligible`` - True only once PX4 reached the takeoff handoff.
* ``px4_boot_nonce`` - identity of the PX4 boot that produced that status.

and two keys out of the Phase 5 bridge's status JSON - the real key names
published by ``Phase5LandingHeadingBridge.status_observation()`` in
``ros_ws/src/phase5_landing_heading/scripts/phase5_landing_heading_bridge.py``:

* ``px4_status_age_sec`` - age of the last PX4 status a real frame carried,
  measured on this machine's monotonic clock at the transport's parse time.
* ``px4_boot_nonce`` - identity of the PX4 boot that produced *that* status.
  Both PX4 status messages derive it from ``GroundAlignment``'s boot nonce, so
  the two must agree.

Nothing else in either status JSON influences the decision, and no configuration
knob can open the gate without a fresh eligible Phase 3 observation carrying the
matching PX4 boot nonce *and* a fresh Phase 5-owned observation of a live PX4 on
that same boot.  A phase-3-only condition can never open it.
"""

from __future__ import annotations

from dataclasses import dataclass
import enum
import json
import math
from typing import Any, Optional


# Key names are taken verbatim from GroundAlignmentBridge.status_observation()
# and Phase5LandingHeadingBridge.status_observation().  They are never guessed
# and never renamed here.
PX4_HANDOFF_ELIGIBLE_KEY = "px4_handoff_eligible"
PX4_BOOT_NONCE_KEY = "px4_boot_nonce"
PX4_STATUS_AGE_KEY = "px4_status_age_sec"

_MAX_UINT64 = 0xFFFFFFFFFFFFFFFF


class GateReason(enum.Enum):
    """Every outcome the gate can report, open and closed alike."""

    OPEN = "open"
    CONFIGURATION_INVALID = "configuration_invalid"
    STATUS_MISSING = "status_missing"
    STATUS_UNPARSEABLE = "status_unparseable"
    STATUS_NOT_OBJECT = "status_not_object"
    BOOT_NONCE_MISSING = "boot_nonce_missing"
    BOOT_NONCE_INVALID = "boot_nonce_invalid"
    STATUS_STALE = "status_stale"
    HANDOFF_NOT_ELIGIBLE = "handoff_not_eligible"
    BOOT_NONCE_CHANGED = "boot_nonce_changed"
    PX4_STATUS_MISSING = "px4_status_missing"
    PX4_STATUS_INVALID = "px4_status_invalid"
    PX4_STATUS_STALE = "px4_status_stale"
    PX4_BOOT_NONCE_MISMATCH = "px4_boot_nonce_mismatch"
    RESET = "reset"


_REASON_TOKENS = {
    GateReason.OPEN: "handoff_observed",
    GateReason.CONFIGURATION_INVALID: "gate_configuration_invalid",
    GateReason.STATUS_MISSING: "phase3_status_missing",
    GateReason.STATUS_UNPARSEABLE: "phase3_status_unparseable",
    GateReason.STATUS_NOT_OBJECT: "phase3_status_not_object",
    GateReason.BOOT_NONCE_MISSING: "px4_boot_nonce_missing",
    GateReason.BOOT_NONCE_INVALID: "px4_boot_nonce_invalid",
    GateReason.STATUS_STALE: "phase3_status_stale",
    GateReason.HANDOFF_NOT_ELIGIBLE: "px4_handoff_not_eligible",
    GateReason.BOOT_NONCE_CHANGED: "px4_boot_nonce_changed",
    GateReason.PX4_STATUS_MISSING: "px4_status_evidence_missing",
    GateReason.PX4_STATUS_INVALID: "px4_status_evidence_invalid",
    GateReason.PX4_STATUS_STALE: "px4_status_evidence_stale",
    GateReason.PX4_BOOT_NONCE_MISMATCH: "px4_status_evidence_boot_nonce_mismatch",
    GateReason.RESET: "gate_reset_awaiting_new_handoff",
}

_REASON_TEXTS = {
    GateReason.OPEN: (
        "Phase 3 handoff observed for the current PX4 boot; Phase 5 heading "
        "evidence may be forwarded"
    ),
    GateReason.CONFIGURATION_INVALID: (
        "gate configuration is invalid; the gate cannot open"
    ),
    GateReason.STATUS_MISSING: (
        "no Phase 3 ground alignment bridge status has been observed"
    ),
    GateReason.STATUS_UNPARSEABLE: (
        "Phase 3 ground alignment bridge status is not valid JSON"
    ),
    GateReason.STATUS_NOT_OBJECT: (
        "Phase 3 ground alignment bridge status JSON is not an object"
    ),
    GateReason.BOOT_NONCE_MISSING: (
        "Phase 3 bridge status carries no PX4 boot nonce"
    ),
    GateReason.BOOT_NONCE_INVALID: (
        "Phase 3 bridge status carries an invalid PX4 boot nonce"
    ),
    GateReason.STATUS_STALE: (
        "Phase 3 bridge status is older than the staleness bound, so freshness "
        "cannot be proven"
    ),
    GateReason.HANDOFF_NOT_ELIGIBLE: (
        "PX4 has not reported px4_handoff_eligible exactly true for this boot"
    ),
    GateReason.BOOT_NONCE_CHANGED: (
        "PX4 boot nonce changed; the previous handoff belongs to a different "
        "PX4 boot and a new observation is required"
    ),
    GateReason.PX4_STATUS_MISSING: (
        "no Phase 5-owned observation of a live PX4 status is available, so the "
        "Phase 3 handoff cannot be corroborated"
    ),
    GateReason.PX4_STATUS_INVALID: (
        "the Phase 5-owned PX4 status observation is not usable evidence"
    ),
    GateReason.PX4_STATUS_STALE: (
        "the Phase 5-owned PX4 status is older than the staleness bound, so the "
        "PX4 link is not demonstrably alive"
    ),
    GateReason.PX4_BOOT_NONCE_MISMATCH: (
        "the live PX4 status belongs to a different boot than the Phase 3 "
        "handoff observation"
    ),
    GateReason.RESET: (
        "gate was explicitly reset; a new fresh eligible handoff observation "
        "is required"
    ),
}


def reason_token(reason: GateReason) -> str:
    """Stable machine token for a gate reason.  Never empty."""

    if not isinstance(reason, GateReason):
        raise TypeError(f"reason must be a GateReason, got {type(reason).__name__}")
    return _REASON_TOKENS[reason]


def reason_text(reason: GateReason) -> str:
    """Human-readable text for a gate reason.  Never empty, distinct per reason."""

    if not isinstance(reason, GateReason):
        raise TypeError(f"reason must be a GateReason, got {type(reason).__name__}")
    return _REASON_TEXTS[reason]


@dataclass(frozen=True)
class GateConfig:
    """Staleness bounds, one per evidence channel.

    Two bounds, because the two channels age for different reasons.  The Phase 3
    bound is a liveness bound on the Phase 3 ROS publisher.  The Phase 5 bound is
    a liveness bound on the PX4 link itself, measured from the transport's parse
    time, and it is the one a replayed Phase 3 payload cannot reset.

    These are the only knobs.  There is deliberately no switch that can open the
    gate without a fresh, eligible, same-boot Phase 3 observation *and* a fresh,
    same-boot Phase 5 observation of a live PX4.
    """

    handoff_status_max_age_sec: float = 0.5
    px4_status_max_age_sec: float = 0.5


@dataclass(frozen=True)
class GateDecision:
    """Immutable outcome of one evaluation."""

    open: bool
    reason: GateReason
    status_age_sec: Optional[float]
    handoff_observed: bool
    handoff_observed_at: Optional[float]
    latched_boot_nonce: Optional[int]
    px4_status_age_sec: Optional[float] = None


def _closed(reason: GateReason, status_age_sec: Optional[float], handoff_observed: bool,
            handoff_observed_at: Optional[float],
            latched_boot_nonce: Optional[int],
            px4_status_age_sec: Optional[float] = None) -> GateDecision:
    return GateDecision(False, reason, status_age_sec, handoff_observed,
                        handoff_observed_at, latched_boot_nonce, px4_status_age_sec)


def _finite_number(value: Any) -> bool:
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(value)
    )


def _valid_boot_nonce(value: Any) -> bool:
    return (
        isinstance(value, int)
        and not isinstance(value, bool)
        and 1 <= value <= _MAX_UINT64
    )


class Phase5HeadingGate:
    """Decides whether Phase 5 heading evidence may be forwarded to PX4.

    Usage: feed every Phase 3 bridge status message in with
    :meth:`observe_status` (stamped with the local receipt time), feed every
    Phase 5 bridge status message in with :meth:`observe_px4_status` (likewise),
    and call :meth:`evaluate` whenever a decision is needed.  The gate is closed
    until a Phase 3 status that is fresh, reports ``px4_handoff_eligible is
    True``, and carries the PX4 boot nonce of the observation that is already
    latched - *and* a Phase 5-owned observation of a live PX4 status on that same
    boot, whose age a replay of the Phase 3 topic cannot reset.
    """

    def __init__(self, config: GateConfig) -> None:
        self._config = config
        self._raw_status: Optional[str] = None
        self._status_received_at: Optional[float] = None
        self._observation_seq = 0
        self._latched_boot_nonce: Optional[int] = None
        self._nonce_change_seq: Optional[int] = None
        self._handoff_observed = False
        self._handoff_observed_at: Optional[float] = None
        self._px4_raw_status: Optional[str] = None
        self._px4_status_received_at: Optional[float] = None
        self._decision = _closed(GateReason.STATUS_MISSING, None, False, None, None)

    # ------------------------------------------------------------------ state

    @property
    def config(self) -> GateConfig:
        return self._config

    @property
    def open(self) -> bool:
        """True only if the most recent :meth:`evaluate` decided to open."""

        return self._decision.open

    @property
    def reason(self) -> GateReason:
        """Reason of the most recent :meth:`evaluate` (or of the last reset)."""

        return self._decision.reason

    @property
    def decision(self) -> GateDecision:
        return self._decision

    @property
    def handoff_observed(self) -> bool:
        """True once a handoff was confirmed for the latched boot nonce.

        Closed states do not by themselves clear this latch; only ``reset()``
        and a PX4 boot nonce change do.
        """

        return self._handoff_observed

    @property
    def handoff_observed_at(self) -> Optional[float]:
        """Monotonic time of the first handoff confirmation for this boot."""

        return self._handoff_observed_at

    @property
    def status_received_at(self) -> Optional[float]:
        return self._status_received_at

    @property
    def latched_boot_nonce(self) -> Optional[int]:
        return self._latched_boot_nonce

    def status_age_sec(self, now_monotonic_sec: float) -> Optional[float]:
        """Age of the most recent Phase 3 observation, or None when there is none."""

        if self._status_received_at is None or not _finite_number(now_monotonic_sec):
            return None
        return float(now_monotonic_sec) - self._status_received_at

    def px4_status_received_at(self) -> Optional[float]:
        return self._px4_status_received_at

    def px4_status_age_sec(self, now_monotonic_sec: float) -> Optional[float]:
        """Age of the PX4 status behind the newest Phase 5 observation.

        The Phase 5 bridge publishes the age the transport measured when it
        parsed a real frame, so this is that age plus the time since this gate
        received the message.  Only a genuinely new frame can move the first
        term down, and re-delivering the message cannot move the second one
        down, so the sum is monotone while PX4 is silent and cannot be reset by
        replaying anything on the Phase 3 side.

        None when there is no Phase 5 observation, when the message did not
        carry a usable age, or when the two clocks used here disagree about the
        order of events - all of which are "not proven fresh", not "fresh".
        """

        if not _finite_number(now_monotonic_sec) or self._px4_status_received_at is None:
            return None
        published_age = self._px4_published_age_sec()
        if published_age is None:
            return None
        elapsed = float(now_monotonic_sec) - self._px4_status_received_at
        if elapsed < 0.0:
            return None
        return published_age + elapsed

    def _px4_published_age_sec(self) -> Optional[float]:
        """The age the Phase 5 bridge reported, or None when it reported none."""

        if self._px4_raw_status is None:
            return None
        try:
            decoded = json.loads(self._px4_raw_status)
        except (TypeError, ValueError):
            return None
        if not isinstance(decoded, dict):
            return None
        published_age = decoded.get(PX4_STATUS_AGE_KEY, None)
        if not _finite_number(published_age) or published_age < 0.0:
            return None
        return float(published_age)

    # --------------------------------------------------------------- mutation

    def observe_status(self, raw_status: Any, received_monotonic_sec: float) -> None:
        """Record one Phase 3 bridge status message.

        The new observation replaces the previous one unconditionally: a
        malformed or ineligible message must never leave an older decision
        standing on a stale buffer.  A non-string payload is recorded as an
        empty string, which decodes as unparseable.
        """

        self._raw_status = raw_status if isinstance(raw_status, str) else ""
        self._status_received_at = (
            float(received_monotonic_sec) if _finite_number(received_monotonic_sec) else None
        )
        self._observation_seq += 1

    def observe_px4_status(self, raw_status: Any, received_monotonic_sec: float) -> None:
        """Record one Phase 5 bridge status message.

        This is the corroborating channel: it carries the age the Phase 5
        transport measured at parse time, which a re-delivered Phase 3 payload
        cannot refresh.  Like :meth:`observe_status`, the new message replaces
        the previous one unconditionally, so a malformed or unreadable message
        can never leave an older corroboration standing.
        """

        self._px4_raw_status = raw_status if isinstance(raw_status, str) else ""
        self._px4_status_received_at = (
            float(received_monotonic_sec) if _finite_number(received_monotonic_sec) else None
        )

    def reset(self) -> None:
        """Close the gate and discard the previous handoff entirely.

        The stored observations on both channels, the latched PX4 boot nonce,
        and the handoff latch are all dropped, so a previously observed handoff
        cannot survive a reset and a new fresh observation is required to open
        again.
        """

        self._raw_status = None
        self._status_received_at = None
        self._observation_seq += 1
        self._latched_boot_nonce = None
        self._nonce_change_seq = None
        self._handoff_observed = False
        self._handoff_observed_at = None
        self._px4_raw_status = None
        self._px4_status_received_at = None
        self._decision = _closed(GateReason.RESET, None, False, None, None)

    # ------------------------------------------------------------- evaluation

    def evaluate(self, now_monotonic_sec: float) -> GateDecision:
        """Recompute the transmit decision.  Closes on anything unproven."""

        if not self._config_is_valid():
            self._decision = _closed(GateReason.CONFIGURATION_INVALID, None,
                                     self._handoff_observed,
                                     self._handoff_observed_at,
                                     self._latched_boot_nonce)
            return self._decision

        if self._raw_status is None:
            self._decision = _closed(GateReason.STATUS_MISSING, None,
                                     self._handoff_observed,
                                     self._handoff_observed_at,
                                     self._latched_boot_nonce)
            return self._decision

        status_age_sec = self.status_age_sec(now_monotonic_sec)
        px4_status_age_sec = self.px4_status_age_sec(now_monotonic_sec)

        decoded = self._decode_status()
        if isinstance(decoded, GateReason):
            self._decision = _closed(decoded, status_age_sec, self._handoff_observed,
                                     self._handoff_observed_at,
                                     self._latched_boot_nonce, px4_status_age_sec)
            return self._decision

        if PX4_BOOT_NONCE_KEY not in decoded or decoded[PX4_BOOT_NONCE_KEY] is None:
            self._decision = _closed(GateReason.BOOT_NONCE_MISSING, status_age_sec,
                                     self._handoff_observed,
                                     self._handoff_observed_at,
                                     self._latched_boot_nonce, px4_status_age_sec)
            return self._decision

        boot_nonce = decoded[PX4_BOOT_NONCE_KEY]
        if not _valid_boot_nonce(boot_nonce):
            self._decision = _closed(GateReason.BOOT_NONCE_INVALID, status_age_sec,
                                     self._handoff_observed,
                                     self._handoff_observed_at,
                                     self._latched_boot_nonce, px4_status_age_sec)
            return self._decision

        if self._latched_boot_nonce is not None and boot_nonce != self._latched_boot_nonce:
            # A different PX4 boot owns this status.  The handoff that was
            # confirmed for the previous boot says nothing about this one, so
            # both the latch and the confirmation are dropped and a later
            # observation is required before the gate can open again.
            self._latched_boot_nonce = boot_nonce
            self._nonce_change_seq = self._observation_seq
            self._handoff_observed = False
            self._handoff_observed_at = None
            self._decision = _closed(GateReason.BOOT_NONCE_CHANGED, status_age_sec, False,
                                     None, boot_nonce, px4_status_age_sec)
            return self._decision

        self._latched_boot_nonce = boot_nonce

        if self._nonce_change_seq is not None and self._observation_seq <= self._nonce_change_seq:
            # Still the very observation that revealed the nonce change: the
            # new boot has not produced an observation of its own yet.
            self._decision = _closed(GateReason.BOOT_NONCE_CHANGED, status_age_sec,
                                     self._handoff_observed,
                                     self._handoff_observed_at, boot_nonce, px4_status_age_sec)
            return self._decision

        if status_age_sec is None or status_age_sec > self._config.handoff_status_max_age_sec:
            self._decision = _closed(GateReason.STATUS_STALE, status_age_sec,
                                     self._handoff_observed,
                                     self._handoff_observed_at, boot_nonce, px4_status_age_sec)
            return self._decision

        # Exactly True.  A truthy non-bool such as 1 or "true" is not the
        # contract PX4 publishes and must never open the gate.
        if decoded.get(PX4_HANDOFF_ELIGIBLE_KEY, None) is not True:
            self._decision = _closed(GateReason.HANDOFF_NOT_ELIGIBLE, status_age_sec,
                                     self._handoff_observed,
                                     self._handoff_observed_at, boot_nonce, px4_status_age_sec)
            return self._decision

        corroboration = self._corroboration(boot_nonce, now_monotonic_sec, px4_status_age_sec)
        if isinstance(corroboration, GateReason):
            self._decision = _closed(corroboration, status_age_sec,
                                     self._handoff_observed,
                                     self._handoff_observed_at, boot_nonce, px4_status_age_sec)
            return self._decision

        if not self._handoff_observed:
            self._handoff_observed = True
            self._handoff_observed_at = float(now_monotonic_sec)
        self._decision = GateDecision(True, GateReason.OPEN, status_age_sec,
                                      self._handoff_observed,
                                      self._handoff_observed_at, boot_nonce,
                                      px4_status_age_sec)
        return self._decision

    # ---------------------------------------------------------------- helpers

    def _config_is_valid(self) -> bool:
        for max_age in (self._config.handoff_status_max_age_sec,
                        self._config.px4_status_max_age_sec):
            if isinstance(max_age, bool) or not isinstance(max_age, (int, float)):
                return False
            if not math.isfinite(max_age) or max_age < 0.0:
                return False
        return True

    def _decode_status(self) -> Any:
        """Return the decoded dict, or the GateReason that closed the gate."""

        try:
            decoded = json.loads(self._raw_status)
        except (TypeError, ValueError):
            return GateReason.STATUS_UNPARSEABLE
        if not isinstance(decoded, dict):
            return GateReason.STATUS_NOT_OBJECT
        return decoded

    def _corroboration(self, boot_nonce: int, now_monotonic_sec: float,
                       px4_status_age_sec: Optional[float]) -> Optional[GateReason]:
        """Whether the Phase 3 handoff is corroborated by a live PX4 on the same boot.

        Returns None when the handoff may be acted on, or the reason it may not.
        Everything here is decided from the Phase 5-owned observation, so a
        replayed Phase 3 payload cannot satisfy it: the age comes from the
        transport's parse stamp, and the boot identity comes from PX4.
        """

        if self._px4_raw_status is None:
            return GateReason.PX4_STATUS_MISSING

        try:
            decoded = json.loads(self._px4_raw_status)
        except (TypeError, ValueError):
            return GateReason.PX4_STATUS_INVALID
        if not isinstance(decoded, dict):
            return GateReason.PX4_STATUS_INVALID

        # A bridge that has never seen a PX4 status publishes a null age and a
        # null nonce; a null age is "no evidence", not "evidence that failed".
        if decoded.get(PX4_STATUS_AGE_KEY, None) is None:
            return GateReason.PX4_STATUS_MISSING
        if px4_status_age_sec is None:
            return GateReason.PX4_STATUS_INVALID

        live_nonce = decoded.get(PX4_BOOT_NONCE_KEY, None)
        if live_nonce is None or live_nonce == 0:
            return GateReason.PX4_STATUS_MISSING
        if not _valid_boot_nonce(live_nonce):
            return GateReason.PX4_STATUS_INVALID
        if live_nonce != boot_nonce:
            return GateReason.PX4_BOOT_NONCE_MISMATCH

        if not _finite_number(now_monotonic_sec):
            return GateReason.PX4_STATUS_STALE
        if px4_status_age_sec > self._config.px4_status_max_age_sec:
            return GateReason.PX4_STATUS_STALE
        return None
