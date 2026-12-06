#!/usr/bin/env python3
"""Phase5-only inference release from fresh PX4-confirmed disarm evidence."""
import math

class Phase5VisionLifecycle:
    def __init__(self):
        self.identity = None
        self.first_active_timestamp = None
        self.complete = False

    @staticmethod
    def identity_of(sample):
        identity = (sample.get('px4_boot_nonce'), sample.get('armed_session_id'))
        if all(isinstance(v, int) and not isinstance(v, bool) and v > 0 for v in identity):
            return identity
        return None

    @staticmethod
    def timestamp(value):
        return value if isinstance(value, int) and not isinstance(value, bool) and value > 0 else None

    def observe(self, payload, now):
        if self.complete or not isinstance(payload, dict):
            return False
        received = payload.get('received_monotonic_sec')
        if (not isinstance(received, (int, float)) or isinstance(received, bool)
                or not math.isfinite(received) or not math.isfinite(now)):
            return False
        envelope_age = now - received
        if not 0 <= envelope_age <= 0.5:
            return False
        messages = payload.get('operator_messages')
        if not isinstance(messages, dict):
            return False
        def fresh(name):
            item = messages.get(name)
            if not isinstance(item, dict):
                return None
            age = item.get('age_sec')
            sample = item.get('sample')
            if (item.get('present') is not True or not isinstance(age, (int, float))
                    or isinstance(age, bool) or not math.isfinite(age)
                    or not 0 <= age or age + envelope_age > 0.5
                    or not isinstance(sample, dict) or sample.get('protocol_version') != 1):
                return None
            return sample

        rollout = fresh('PHASE5_OPERATOR_ROLLOUT')
        if rollout and rollout.get('session_active') in (True, 1):
            identity = self.identity_of(rollout)
            timestamp = self.timestamp(rollout.get('timestamp'))
            if identity is not None and timestamp is not None:
                if identity != self.identity:
                    self.identity = identity
                    self.first_active_timestamp = timestamp
        disarm = fresh('PHASE5_OPERATOR_DISARM')
        if not disarm or self.identity is None:
            return False
        timestamp = self.timestamp(disarm.get('disarm_timestamp'))
        reported_at = self.timestamp(disarm.get('timestamp'))
        if (timestamp is None or reported_at is None or timestamp > reported_at
                or timestamp < self.first_active_timestamp):
            return False
        transition = disarm.get('disarm_transition')
        if transition == 1:
            if (self.identity_of(disarm) != self.identity
                    or disarm.get('disarm_executed') not in (True, 1)):
                return False
        elif transition == 2:
            # Commander may clear its binding before the native landing disarm. A zero binding
            # alone proves nothing: independently require the retained flight record and actual
            # vehicle arming state from the new outbound observation, after the disarm timestamp.
            origin = fresh('PHASE5_OPERATOR_ORIGIN')
            if not origin or self.identity_of(origin) != self.identity:
                return False
            if (origin.get('vehicle_status_valid') not in (True, 1)
                    or origin.get('vehicle_armed') not in (False, 0)
                    or self.timestamp(origin.get('vehicle_status_timestamp')) is None
                    or origin['vehicle_status_timestamp'] < timestamp
                    or self.timestamp(origin.get('timestamp')) is None
                    or origin['timestamp'] < timestamp
                    or not 0 <= origin['timestamp'] - origin['vehicle_status_timestamp'] <= 500000):
                return False
            raw_identity = (disarm.get('px4_boot_nonce'), disarm.get('armed_session_id'))
            if raw_identity != (0, 0) and self.identity_of(disarm) != self.identity:
                return False
        else:
            return False
        self.complete = True
        return True
