#!/usr/bin/env python3
from __future__ import annotations

import math
import time

import rospy
from std_msgs.msg import Bool, Float32, String


class RunwayCleanController:
    """Temporary heading-first controller for runway trend alignment validation."""

    MODE_HEADING_FIRST = "heading_first"
    MODE_LATERAL_ONLY = "lateral_only"
    PHASE_HEADING_FIRST = "HEADING_FIRST"
    PHASE_SINGLE_BOUNDARY_ACQUIRE = "SINGLE_BOUNDARY_ACQUIRE"
    PHASE_VP_HEADING_ACQUIRE = "VP_HEADING_ACQUIRE"
    PHASE_RUNWAY_PARALLEL_HOLD = "RUNWAY_PARALLEL_HOLD"
    PHASE_LATERAL_ONLY = "PHASE_1A_LATERAL_ONLY"
    PHASE_FAILSAFE = "FAILSAFE"

    def __init__(self) -> None:
        self.interface_valid_topic = rospy.get_param(
            "~interface_valid_topic", "/runway_vision/interface_valid"
        )
        self.lateral_topic = rospy.get_param(
            "~lateral_topic", "/runway_vision/lateral_error_runway_half_width"
        )
        self.confidence_topic = rospy.get_param("~confidence_topic", "/runway_vision/confidence")
        self.heading_topic = rospy.get_param("~heading_topic", "/runway_vision/heading_error_deg")
        self.heading_source_topic = rospy.get_param(
            "~heading_source_topic", "/runway_vision/heading_error_source"
        )

        self.controller_mode = str(rospy.get_param("~controller_mode", self.MODE_HEADING_FIRST))
        self.k_lat = float(rospy.get_param("~K_lat", -0.3))
        self.k_head = float(rospy.get_param("~K_head", -0.005))
        self.max_abs_steer_cmd = abs(float(rospy.get_param("~max_abs_steer_cmd", 0.3)))
        self.control_rate_hz = float(rospy.get_param("~control_rate_hz", 20.0))
        self.input_timeout_sec = float(rospy.get_param("~input_timeout_sec", 2.0))
        self.enable_confidence_gate = bool(rospy.get_param("~enable_confidence_gate", False))
        self.confidence_threshold = float(rospy.get_param("~confidence_threshold", 0.0))
        self.enable_filter = bool(rospy.get_param("~enable_filter", False))
        self.filter_alpha = float(rospy.get_param("~filter_alpha", 1.0))
        self.boundary_guard_enabled = bool(rospy.get_param("~boundary_guard_enabled", True))
        self.boundary_activation_threshold = abs(
            float(rospy.get_param("~boundary_activation_threshold", 0.55))
        )
        self.boundary_release_threshold = abs(
            float(rospy.get_param("~boundary_release_threshold", 0.20))
        )
        self.boundary_release_threshold = min(
            self.boundary_release_threshold,
            self.boundary_activation_threshold,
        )
        self.k_boundary = float(rospy.get_param("~K_boundary", -0.08))
        self.max_abs_boundary_term = abs(float(rospy.get_param("~max_abs_boundary_term", 0.08)))
        self.boundary_guard_min_heading_error_deg = abs(
            float(rospy.get_param("~boundary_guard_min_heading_error_deg", 0.0))
        )
        self.heading_boost_enabled = bool(rospy.get_param("~heading_boost_enabled", False))
        self.heading_boost_start_deg = abs(float(rospy.get_param("~heading_boost_start_deg", 5.0)))
        self.heading_boost_full_deg = abs(float(rospy.get_param("~heading_boost_full_deg", 20.0)))
        self.max_heading_boost = max(1.0, abs(float(rospy.get_param("~max_heading_boost", 2.0))))
        self.max_acquire_heading_boost = max(
            1.0,
            abs(float(rospy.get_param("~max_acquire_heading_boost", 2.5))),
        )
        self.max_vp_heading_boost = max(
            1.0,
            abs(float(rospy.get_param("~max_vp_heading_boost", 1.5))),
        )
        self.vp_heading_acquire_enabled = bool(
            rospy.get_param("~vp_heading_acquire_enabled", True)
        )
        self.vp_heading_acquire_threshold_deg = abs(
            float(rospy.get_param("~vp_heading_acquire_threshold_deg", 15.0))
        )
        self.vp_heading_acquire_release_deg = abs(
            float(rospy.get_param("~vp_heading_acquire_release_deg", 2.0))
        )
        self.vp_heading_acquire_release_deg = min(
            self.vp_heading_acquire_release_deg,
            self.vp_heading_acquire_threshold_deg,
        )
        self.vp_heading_acquire_release_count = max(
            1,
            int(rospy.get_param("~vp_heading_acquire_release_count", 1)),
        )
        self.max_vp_acquire_heading_boost = max(
            1.0,
            abs(float(rospy.get_param("~max_vp_acquire_heading_boost", 2.8))),
        )
        self.runway_parallel_hold_enabled = bool(
            rospy.get_param("~runway_parallel_hold_enabled", False)
        )
        self.runway_parallel_hold_enter_deg = abs(
            float(rospy.get_param("~runway_parallel_hold_enter_deg", 2.0))
        )
        self.runway_parallel_hold_release_deg = abs(
            float(rospy.get_param("~runway_parallel_hold_release_deg", 5.0))
        )
        self.runway_parallel_hold_release_deg = max(
            self.runway_parallel_hold_release_deg,
            self.runway_parallel_hold_enter_deg,
        )
        self.runway_parallel_hold_enter_count = max(
            1,
            int(rospy.get_param("~runway_parallel_hold_enter_count", 1)),
        )
        self.single_boundary_acquire_enabled = bool(
            rospy.get_param("~single_boundary_acquire_enabled", True)
        )
        self.k_single_boundary_acquire = float(
            rospy.get_param("~K_single_boundary_acquire", self.k_boundary)
        )
        self.min_abs_single_boundary_acquire_cmd = abs(
            float(rospy.get_param("~min_abs_single_boundary_acquire_cmd", 0.08))
        )
        self.max_abs_single_boundary_acquire_cmd = abs(
            float(rospy.get_param("~max_abs_single_boundary_acquire_cmd", 0.18))
        )
        self.lock_single_boundary_acquire_direction = bool(
            rospy.get_param("~lock_single_boundary_acquire_direction", True)
        )
        self.vp_enter_required_count = max(
            1,
            int(rospy.get_param("~vp_enter_required_count", 3)),
        )
        self.fail_on_vp_lost_after_entry = bool(
            rospy.get_param("~fail_on_vp_lost_after_entry", True)
        )

        self.interface_valid: bool | None = None
        self.lateral_error: float | None = None
        self.confidence: float | None = None
        self.heading_error_deg: float | None = None
        self.raw_heading_error_source = "unknown"
        self.heading_error_source = "unknown"
        self.vp_candidate_count = 0
        self.vp_heading_acquire_latched = False
        self.vp_heading_acquire_release_candidate_count = 0
        self.vp_heading_acquire_last_heading_time: float | None = None
        self.runway_parallel_hold_candidate_count = 0
        self.runway_parallel_hold_last_heading_time: float | None = None
        self.runway_parallel_hold_latched = False
        self.boundary_guard_latched = False
        self.single_boundary_acquire_direction: float | None = None
        self.last_interface_time: float | None = None
        self.last_lateral_time: float | None = None
        self.last_confidence_time: float | None = None
        self.last_heading_time: float | None = None
        self.last_heading_source_time: float | None = None
        self.last_filtered_cmd = 0.0

        rospy.Subscriber(self.interface_valid_topic, Bool, self.interface_cb, queue_size=1)
        rospy.Subscriber(self.lateral_topic, Float32, self.lateral_cb, queue_size=1)
        rospy.Subscriber(self.confidence_topic, Float32, self.confidence_cb, queue_size=1)
        rospy.Subscriber(self.heading_topic, Float32, self.heading_cb, queue_size=1)
        rospy.Subscriber(self.heading_source_topic, String, self.heading_source_cb, queue_size=1)

        self.steer_pub = rospy.Publisher("~steer_cmd", Float32, queue_size=1)
        self.valid_pub = rospy.Publisher("~valid", Bool, queue_size=1)
        self.lateral_term_pub = rospy.Publisher("~lateral_term", Float32, queue_size=1)
        self.heading_term_pub = rospy.Publisher("~heading_term", Float32, queue_size=1)
        self.cmd_raw_pub = rospy.Publisher("~cmd_raw", Float32, queue_size=1)
        self.cmd_clamped_pub = rospy.Publisher("~cmd_clamped", Float32, queue_size=1)
        self.cmd_filtered_pub = rospy.Publisher("~cmd_filtered", Float32, queue_size=1)
        self.phase_pub = rospy.Publisher("~phase", String, queue_size=1)
        self.failsafe_reason_pub = rospy.Publisher("~failsafe_reason", String, queue_size=1)
        self.boundary_guard_active_pub = rospy.Publisher(
            "~boundary_guard_active", Bool, queue_size=1
        )
        self.boundary_risk_metric_pub = rospy.Publisher(
            "~boundary_risk_metric", Float32, queue_size=1
        )
        self.boundary_term_raw_pub = rospy.Publisher("~boundary_term_raw", Float32, queue_size=1)
        self.heading_boost_factor_pub = rospy.Publisher(
            "~heading_boost_factor", Float32, queue_size=1
        )
        self.heading_error_source_pub = rospy.Publisher("~heading_error_source", String, queue_size=1)

        self.timer = rospy.Timer(
            rospy.Duration(1.0 / max(self.control_rate_hz, 1e-3)),
            self.timer_cb,
        )
        rospy.loginfo(
            (
                "runway_clean_controller running: mode=%s K_lat=%.3f K_head=%.4f "
                "max_abs_steer_cmd=%.3f rate=%.1f Hz boundary_guard=%s "
                "threshold=%.3f release=%.3f K_boundary=%.3f max_boundary=%.3f "
                "boundary_min_heading=%.3f "
                "heading_boost=%s start=%.3f full=%.3f max=%.3f "
                "acquire_max=%.3f vp_max=%.3f vp_acquire=%s vp_acquire_threshold=%.3f "
                "vp_acquire_release=%.3f vp_acquire_release_count=%d "
                "vp_acquire_max=%.3f parallel_hold=%s parallel_enter=%.3f "
                "parallel_release=%.3f parallel_enter_count=%d single_boundary_acquire=%s "
                "K_single=%.3f min_single=%.3f max_single=%.3f lock_single=%s "
                "vp_enter_count=%d fail_on_vp_lost=%s"
            ),
            self.controller_mode,
            self.k_lat,
            self.k_head,
            self.max_abs_steer_cmd,
            self.control_rate_hz,
            self.boundary_guard_enabled,
            self.boundary_activation_threshold,
            self.boundary_release_threshold,
            self.k_boundary,
            self.max_abs_boundary_term,
            self.boundary_guard_min_heading_error_deg,
            self.heading_boost_enabled,
            self.heading_boost_start_deg,
            self.heading_boost_full_deg,
            self.max_heading_boost,
            self.max_acquire_heading_boost,
            self.max_vp_heading_boost,
            self.vp_heading_acquire_enabled,
            self.vp_heading_acquire_threshold_deg,
            self.vp_heading_acquire_release_deg,
            self.vp_heading_acquire_release_count,
            self.max_vp_acquire_heading_boost,
            self.runway_parallel_hold_enabled,
            self.runway_parallel_hold_enter_deg,
            self.runway_parallel_hold_release_deg,
            self.runway_parallel_hold_enter_count,
            self.single_boundary_acquire_enabled,
            self.k_single_boundary_acquire,
            self.min_abs_single_boundary_acquire_cmd,
            self.max_abs_single_boundary_acquire_cmd,
            self.lock_single_boundary_acquire_direction,
            self.vp_enter_required_count,
            self.fail_on_vp_lost_after_entry,
        )

    def interface_cb(self, msg: Bool) -> None:
        self.interface_valid = bool(msg.data)
        self.last_interface_time = time.time()

    def lateral_cb(self, msg: Float32) -> None:
        value = float(msg.data)
        self.lateral_error = value if math.isfinite(value) else None
        self.last_lateral_time = time.time()

    def confidence_cb(self, msg: Float32) -> None:
        value = float(msg.data)
        self.confidence = value if math.isfinite(value) else None
        self.last_confidence_time = time.time()

    def heading_cb(self, msg: Float32) -> None:
        value = float(msg.data)
        self.heading_error_deg = value if math.isfinite(value) else None
        self.last_heading_time = time.time()

    def heading_source_cb(self, msg: String) -> None:
        raw_source = str(msg.data)
        self.raw_heading_error_source = raw_source
        self.last_heading_source_time = time.time()

        if raw_source == "vanishing_point":
            self.vp_candidate_count += 1
            if self.vp_candidate_count >= self.vp_enter_required_count:
                self.heading_error_source = "vanishing_point"
            elif self.heading_error_source not in ("vanishing_point", "vp_lost"):
                self.heading_error_source = "centerline_acquire"
            return

        self.vp_candidate_count = 0
        if self.heading_error_source == "vanishing_point" and self.fail_on_vp_lost_after_entry:
            self.heading_error_source = "vp_lost"
            return
        if self.heading_error_source != "vp_lost":
            self.heading_error_source = raw_source

    def timer_cb(self, _event: rospy.timer.TimerEvent) -> None:
        now = time.time()
        valid, reason = self.input_is_valid(now)

        if not valid:
            self.single_boundary_acquire_direction = None
            self.vp_heading_acquire_latched = False
            self.vp_heading_acquire_release_candidate_count = 0
            self.vp_heading_acquire_last_heading_time = None
            self.runway_parallel_hold_candidate_count = 0
            self.runway_parallel_hold_last_heading_time = None
            self.runway_parallel_hold_latched = False
            self.boundary_guard_latched = False
            raw_cmd = 0.0
            clamped_cmd = 0.0
            filtered_cmd = 0.0
            lateral_term = 0.0
            heading_term = 0.0
            boundary_guard_active = False
            boundary_risk_metric = 0.0
            boundary_term_raw = 0.0
            heading_boost_factor = 1.0
            heading_error_source = self.heading_error_source
            phase = self.PHASE_FAILSAFE
        else:
            (
                lateral_term,
                heading_term,
                raw_cmd,
                phase,
                boundary_guard_active,
                boundary_risk_metric,
                boundary_term_raw,
                heading_boost_factor,
                heading_error_source,
            ) = self.compute_command_terms()
            clamped_cmd = self.clamp(raw_cmd, -self.max_abs_steer_cmd, self.max_abs_steer_cmd)
            filtered_cmd = self.filter_cmd(clamped_cmd)
            reason = "OK"

        self.publish_state(
            steer_cmd=filtered_cmd,
            valid=valid,
            lateral_term=lateral_term,
            heading_term=heading_term,
            cmd_raw=raw_cmd,
            cmd_clamped=clamped_cmd,
            cmd_filtered=filtered_cmd,
            phase=phase,
            failsafe_reason=reason,
            boundary_guard_active=boundary_guard_active,
            boundary_risk_metric=boundary_risk_metric,
            boundary_term_raw=boundary_term_raw,
            heading_boost_factor=heading_boost_factor,
            heading_error_source=heading_error_source,
        )

    def input_is_valid(self, now: float) -> tuple[bool, str]:
        if self.interface_valid is None or self.last_interface_time is None:
            return False, "missing_interface_valid"
        if now - self.last_interface_time > self.input_timeout_sec:
            return False, "stale_interface_valid"
        if not self.interface_valid:
            return False, "interface_invalid"

        if self.controller_mode == self.MODE_HEADING_FIRST:
            if self.last_heading_source_time is None:
                return False, "missing_heading_source"
            if now - self.last_heading_source_time > self.input_timeout_sec:
                return False, "stale_heading_source"
            if self.heading_error_source == "vp_lost":
                return False, "vp_lost"
            if self.heading_error_deg is None or self.last_heading_time is None:
                return False, "missing_heading_error"
            if now - self.last_heading_time > self.input_timeout_sec:
                return False, "stale_heading_error"
            if not math.isfinite(self.heading_error_deg):
                return False, "invalid_heading_error"
        else:
            if self.lateral_error is None or self.last_lateral_time is None:
                return False, "missing_lateral_error"
            if now - self.last_lateral_time > self.input_timeout_sec:
                return False, "stale_lateral_error"
            if not math.isfinite(self.lateral_error):
                return False, "invalid_lateral_error"

        if self.enable_confidence_gate:
            if self.confidence is None or self.last_confidence_time is None:
                return False, "missing_confidence"
            if now - self.last_confidence_time > self.input_timeout_sec:
                return False, "stale_confidence"
            if self.confidence < self.confidence_threshold:
                return False, "confidence_below_threshold"

        return True, "OK"

    def compute_command_terms(self) -> tuple[float, float, float, str, bool, float, float, float, str]:
        if self.controller_mode == self.MODE_HEADING_FIRST:
            heading_error = float(self.heading_error_deg)
            heading_source = self.heading_error_source
            vp_heading_acquire_active = self.update_vp_heading_acquire_latch(
                heading_error,
                heading_source,
            )
            if heading_source != "vanishing_point" or vp_heading_acquire_active:
                self.runway_parallel_hold_candidate_count = 0
                self.runway_parallel_hold_last_heading_time = None
                self.runway_parallel_hold_latched = False
            elif self.runway_parallel_hold_enabled:
                heading_abs = abs(heading_error)
                if self.last_heading_time != self.runway_parallel_hold_last_heading_time:
                    self.runway_parallel_hold_last_heading_time = self.last_heading_time
                    if heading_abs <= self.runway_parallel_hold_enter_deg:
                        self.runway_parallel_hold_candidate_count += 1
                    else:
                        self.runway_parallel_hold_candidate_count = 0

                if heading_abs >= self.runway_parallel_hold_release_deg:
                    self.runway_parallel_hold_candidate_count = 0
                    self.runway_parallel_hold_latched = False
                elif (
                    self.runway_parallel_hold_candidate_count
                    >= self.runway_parallel_hold_enter_count
                ):
                    self.runway_parallel_hold_latched = True

            heading_boost_factor = self.compute_heading_boost_factor(
                heading_error,
                heading_source,
                self.max_vp_acquire_heading_boost if vp_heading_acquire_active else None,
            )
            if self.runway_parallel_hold_latched:
                heading_boost_factor = 1.0
                heading_term = 0.0
            else:
                heading_term = self.k_head * heading_error * heading_boost_factor
            lateral_term = 0.0
            boundary_guard_active = False
            boundary_risk_metric = 0.0
            boundary_term_raw = 0.0

            if self.lateral_error is not None and math.isfinite(self.lateral_error):
                lateral_error = float(self.lateral_error)
                if self.single_boundary_acquire_enabled and heading_source == "centerline_acquire":
                    boundary_risk_metric = lateral_error * heading_error
                    boundary_term_raw = self.k_single_boundary_acquire * lateral_error
                    if (
                        self.lock_single_boundary_acquire_direction
                        and self.single_boundary_acquire_direction is None
                        and abs(boundary_term_raw) > 1e-6
                    ):
                        self.single_boundary_acquire_direction = math.copysign(1.0, boundary_term_raw)

                    lateral_term_sign = math.copysign(1.0, boundary_term_raw)
                    if (
                        self.lock_single_boundary_acquire_direction
                        and self.single_boundary_acquire_direction is not None
                    ):
                        lateral_term_sign = self.single_boundary_acquire_direction

                    lateral_term_mag = min(
                        abs(boundary_term_raw),
                        self.max_abs_single_boundary_acquire_cmd,
                    )
                    lateral_term = lateral_term_sign * lateral_term_mag
                    if (
                        abs(lateral_term) < self.min_abs_single_boundary_acquire_cmd
                        and abs(boundary_term_raw) > 1e-6
                    ):
                        lateral_term = math.copysign(
                            self.min_abs_single_boundary_acquire_cmd,
                            lateral_term,
                        )
                    boundary_guard_active = abs(lateral_error) >= self.boundary_activation_threshold
                    return (
                        lateral_term,
                        0.0,
                        lateral_term,
                        self.PHASE_SINGLE_BOUNDARY_ACQUIRE,
                        boundary_guard_active,
                        boundary_risk_metric,
                        boundary_term_raw,
                        heading_boost_factor,
                        heading_source,
                    )

                self.single_boundary_acquire_direction = None
                boundary_risk_metric = lateral_error * heading_error
                abs_lateral_error = abs(lateral_error)
                if abs_lateral_error >= self.boundary_activation_threshold:
                    self.boundary_guard_latched = True
                elif abs_lateral_error <= self.boundary_release_threshold:
                    self.boundary_guard_latched = False

                outward_risk_active = (
                    boundary_risk_metric > 0.0
                    and abs(heading_error) >= self.boundary_guard_min_heading_error_deg
                )
                if (
                    self.boundary_guard_enabled
                    and self.boundary_guard_latched
                    and outward_risk_active
                ):
                    boundary_guard_active = True
                    boundary_term_raw = self.k_boundary * lateral_error
                    lateral_term = self.clamp(
                        boundary_term_raw,
                        -self.max_abs_boundary_term,
                        self.max_abs_boundary_term,
                    )

            raw_cmd = heading_term + lateral_term
            return (
                lateral_term,
                heading_term,
                raw_cmd,
                self.compute_heading_phase(vp_heading_acquire_active),
                boundary_guard_active,
                boundary_risk_metric,
                boundary_term_raw,
                heading_boost_factor,
                heading_source,
            )

        lateral_term = self.k_lat * float(self.lateral_error)
        heading_term = 0.0
        return lateral_term, heading_term, lateral_term, self.PHASE_LATERAL_ONLY, False, 0.0, 0.0, 1.0, self.heading_error_source

    def update_vp_heading_acquire_latch(self, heading_error: float, heading_source: str) -> bool:
        if not self.vp_heading_acquire_enabled or heading_source != "vanishing_point":
            self.vp_heading_acquire_latched = False
            self.vp_heading_acquire_release_candidate_count = 0
            self.vp_heading_acquire_last_heading_time = None
            return False

        heading_abs = abs(heading_error)
        if heading_abs >= self.vp_heading_acquire_threshold_deg:
            self.vp_heading_acquire_latched = True
            self.vp_heading_acquire_release_candidate_count = 0
            self.vp_heading_acquire_last_heading_time = self.last_heading_time
            return True

        if self.vp_heading_acquire_latched:
            if self.last_heading_time != self.vp_heading_acquire_last_heading_time:
                self.vp_heading_acquire_last_heading_time = self.last_heading_time
                if heading_abs <= self.vp_heading_acquire_release_deg:
                    self.vp_heading_acquire_release_candidate_count += 1
                else:
                    self.vp_heading_acquire_release_candidate_count = 0

            if (
                self.vp_heading_acquire_release_candidate_count
                >= self.vp_heading_acquire_release_count
            ):
                self.vp_heading_acquire_latched = False
                self.vp_heading_acquire_release_candidate_count = 0

        return self.vp_heading_acquire_latched

    def compute_heading_phase(self, vp_heading_acquire_active: bool) -> str:
        if vp_heading_acquire_active:
            return self.PHASE_VP_HEADING_ACQUIRE
        if self.runway_parallel_hold_latched:
            return self.PHASE_RUNWAY_PARALLEL_HOLD
        return self.PHASE_HEADING_FIRST

    def compute_heading_boost_factor(
        self,
        heading_error_deg: float,
        heading_source: str,
        max_boost_override: float | None = None,
    ) -> float:
        if not self.heading_boost_enabled:
            return 1.0

        heading_abs = abs(heading_error_deg)
        if heading_abs <= self.heading_boost_start_deg:
            return 1.0

        if self.heading_boost_full_deg <= self.heading_boost_start_deg:
            return self.max_heading_boost

        span = self.heading_boost_full_deg - self.heading_boost_start_deg
        normalized = self.clamp((heading_abs - self.heading_boost_start_deg) / span, 0.0, 1.0)
        if max_boost_override is not None:
            max_boost = max(1.0, abs(max_boost_override))
        else:
            max_boost = self.max_heading_boost
            if heading_source == "centerline_acquire":
                max_boost = self.max_acquire_heading_boost
            elif heading_source == "vanishing_point":
                max_boost = self.max_vp_heading_boost
        return 1.0 + (max_boost - 1.0) * normalized

    def filter_cmd(self, clamped_cmd: float) -> float:
        if not self.enable_filter:
            self.last_filtered_cmd = clamped_cmd
            return clamped_cmd

        alpha = self.clamp(self.filter_alpha, 0.0, 1.0)
        filtered = alpha * clamped_cmd + (1.0 - alpha) * self.last_filtered_cmd
        self.last_filtered_cmd = filtered
        return filtered

    def publish_state(
        self,
        steer_cmd: float,
        valid: bool,
        lateral_term: float,
        heading_term: float,
        cmd_raw: float,
        cmd_clamped: float,
        cmd_filtered: float,
        phase: str,
        failsafe_reason: str,
        boundary_guard_active: bool,
        boundary_risk_metric: float,
        boundary_term_raw: float,
        heading_boost_factor: float,
        heading_error_source: str,
    ) -> None:
        self.steer_pub.publish(Float32(steer_cmd))
        self.valid_pub.publish(Bool(valid))
        self.lateral_term_pub.publish(Float32(lateral_term))
        self.heading_term_pub.publish(Float32(heading_term))
        self.cmd_raw_pub.publish(Float32(cmd_raw))
        self.cmd_clamped_pub.publish(Float32(cmd_clamped))
        self.cmd_filtered_pub.publish(Float32(cmd_filtered))
        self.phase_pub.publish(String(phase))
        self.failsafe_reason_pub.publish(String(failsafe_reason))
        self.boundary_guard_active_pub.publish(Bool(boundary_guard_active))
        self.boundary_risk_metric_pub.publish(Float32(boundary_risk_metric))
        self.boundary_term_raw_pub.publish(Float32(boundary_term_raw))
        self.heading_boost_factor_pub.publish(Float32(heading_boost_factor))
        self.heading_error_source_pub.publish(String(heading_error_source))

    @staticmethod
    def clamp(value: float, lo: float, hi: float) -> float:
        return max(lo, min(hi, value))


def main() -> None:
    rospy.init_node("runway_clean_controller")
    RunwayCleanController()
    rospy.spin()


if __name__ == "__main__":
    main()
