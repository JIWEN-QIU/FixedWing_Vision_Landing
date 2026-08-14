import unittest

from scripts.native_sdf_recovery.monitor import (
    FlightState,
    ObservationMonitor,
    ObservationSource,
    ObservationTermination,
    ReadinessObservation,
    TraceObservation,
)


class Callback:
    def __init__(self, *results):
        self.results = list(results)
        self.calls = 0

    def __call__(self):
        self.calls += 1
        if not self.results:
            raise AssertionError("monitor read beyond the supplied fake observations")
        return self.results.pop(0)


def monitor(ulog_ready, gazebo_ready, ulog_trace, gazebo_trace, max_polls=1):
    return ObservationMonitor(
        ulog_readiness=ulog_ready,
        gazebo_readiness=gazebo_ready,
        ulog_trace=ulog_trace,
        gazebo_trace=gazebo_trace,
        max_polls=max_polls,
    )


class ObservationMonitorContractTest(unittest.TestCase):
    def test_stops_after_the_configured_poll_bound(self):
        ulog_ready = Callback(*([ReadinessObservation(True)] * 3))
        gazebo_ready = Callback(*([ReadinessObservation(True)] * 3))
        ulog_trace = Callback(*([TraceObservation()] * 3))
        gazebo_trace = Callback(*([TraceObservation()] * 3))

        outcome = monitor(ulog_ready, gazebo_ready, ulog_trace, gazebo_trace, max_polls=3).observe()

        self.assertEqual(outcome.termination, ObservationTermination.TIMEOUT)
        self.assertEqual(outcome.polls, 3)
        self.assertEqual((ulog_ready.calls, gazebo_ready.calls, ulog_trace.calls, gazebo_trace.calls), (3, 3, 3, 3))

    def test_ulog_safety_trigger_returns_before_any_other_source_is_read(self):
        ulog_ready = Callback(ReadinessObservation(False, safety_triggered=True, reason="ulog crash"))
        gazebo_ready = Callback(ReadinessObservation(True))
        ulog_trace = Callback(TraceObservation())
        gazebo_trace = Callback(TraceObservation())

        outcome = monitor(ulog_ready, gazebo_ready, ulog_trace, gazebo_trace).observe()

        self.assertEqual(outcome.termination, ObservationTermination.SAFETY_TRIGGER)
        self.assertEqual(outcome.trigger_source, ObservationSource.ULOG)
        self.assertEqual((gazebo_ready.calls, ulog_trace.calls, gazebo_trace.calls), (0, 0, 0))

    def test_gazebo_safety_trigger_returns_without_reading_any_trace(self):
        ulog_ready = Callback(ReadinessObservation(True))
        gazebo_ready = Callback(ReadinessObservation(True, safety_triggered=True, reason="gazebo collision"))
        ulog_trace = Callback(TraceObservation())
        gazebo_trace = Callback(TraceObservation())

        outcome = monitor(ulog_ready, gazebo_ready, ulog_trace, gazebo_trace).observe()

        self.assertEqual(outcome.termination, ObservationTermination.SAFETY_TRIGGER)
        self.assertEqual(outcome.trigger_source, ObservationSource.GAZEBO)
        self.assertEqual((ulog_trace.calls, gazebo_trace.calls), (0, 0))

    def test_trace_safety_trigger_does_not_read_the_second_trace_after_triggering(self):
        ulog_ready = Callback(ReadinessObservation(True))
        gazebo_ready = Callback(ReadinessObservation(True))
        ulog_trace = Callback(TraceObservation(safety_triggered=True, reason="ulog failsafe"))
        gazebo_trace = Callback(TraceObservation())

        outcome = monitor(ulog_ready, gazebo_ready, ulog_trace, gazebo_trace).observe()

        self.assertEqual(outcome.termination, ObservationTermination.SAFETY_TRIGGER)
        self.assertEqual(outcome.trigger_source, ObservationSource.ULOG)
        self.assertEqual(gazebo_trace.calls, 0)

    def test_missing_one_source_readiness_still_reads_the_ready_gazebo_source_for_safety(self):
        ulog_ready = Callback(ReadinessObservation(False))
        gazebo_ready = Callback(ReadinessObservation(True))
        ulog_trace = Callback(TraceObservation())
        gazebo_trace = Callback(TraceObservation())

        outcome = monitor(ulog_ready, gazebo_ready, ulog_trace, gazebo_trace).observe()

        self.assertEqual(outcome.termination, ObservationTermination.TIMEOUT)
        self.assertFalse(outcome.ulog_ready)
        self.assertEqual((ulog_trace.calls, gazebo_trace.calls), (0, 1))

    def test_ready_gazebo_source_can_stop_even_while_ulog_is_not_yet_stable(self):
        outcome = monitor(
            Callback(ReadinessObservation(False)),
            Callback(ReadinessObservation(True)),
            Callback(TraceObservation()),
            Callback(TraceObservation(safety_triggered=True, reason="gazebo anomaly")),
        ).observe()

        self.assertEqual(outcome.termination, ObservationTermination.SAFETY_TRIGGER)
        self.assertEqual(outcome.trigger_source, ObservationSource.GAZEBO)

    def test_both_landed_sources_produce_a_safe_to_disarm_complete_outcome(self):
        outcome = monitor(
            Callback(ReadinessObservation(True, landed=True)),
            Callback(ReadinessObservation(True, landed=True)),
            Callback(TraceObservation(complete=True, landed=True)),
            Callback(TraceObservation(complete=True, landed=True)),
        ).observe()

        self.assertEqual(outcome.termination, ObservationTermination.COMPLETE)
        self.assertEqual(outcome.flight_state, FlightState.LANDED)
        self.assertTrue(outcome.safe_to_disarm)

    def test_gazebo_liftoff_completion_defers_ulog_stability_to_post_stop_finalization(self):
        outcome = monitor(
            Callback(ReadinessObservation(False)),
            Callback(ReadinessObservation(True, landed=False)),
            Callback(TraceObservation()),
            Callback(TraceObservation(complete=True, landed=False)),
        ).observe()

        self.assertEqual(outcome.termination, ObservationTermination.COMPLETE)
        self.assertTrue(outcome.airborne)
        self.assertFalse(outcome.safe_to_disarm)

    def test_any_airborne_source_produces_an_unsafe_to_disarm_outcome(self):
        outcome = monitor(
            Callback(ReadinessObservation(True, landed=True)),
            Callback(ReadinessObservation(True, landed=False)),
            Callback(TraceObservation(complete=True, landed=True)),
            Callback(TraceObservation(complete=True, landed=False)),
        ).observe()

        self.assertEqual(outcome.termination, ObservationTermination.COMPLETE)
        self.assertEqual(outcome.flight_state, FlightState.AIRBORNE)
        self.assertFalse(outcome.safe_to_disarm)

    def test_nonzero_runtime_poll_interval_is_injected_and_never_runs_after_terminal_poll(self):
        sleeps = []
        outcome = ObservationMonitor(
            ulog_readiness=Callback(ReadinessObservation(True), ReadinessObservation(True)),
            gazebo_readiness=Callback(ReadinessObservation(True), ReadinessObservation(True)),
            ulog_trace=Callback(TraceObservation(), TraceObservation()),
            gazebo_trace=Callback(TraceObservation(), TraceObservation()),
            max_polls=2,
            poll_interval_seconds=0.25,
            sleeper=sleeps.append,
        ).observe()

        self.assertEqual(outcome.termination, ObservationTermination.TIMEOUT)
        self.assertEqual(sleeps, [0.25])

    def test_monotonic_deadline_stops_before_a_second_poll_and_bounds_passive_receive(self):
        moments = iter((100.0, 100.0, 100.2))
        remaining = []
        outcome = ObservationMonitor(
            ulog_readiness=Callback(ReadinessObservation(False)), gazebo_readiness=Callback(ReadinessObservation(False)),
            ulog_trace=Callback(TraceObservation()), gazebo_trace=Callback(TraceObservation()), max_polls=600,
            max_wall_seconds=0.1, clock=lambda: next(moments),
            passive_telemetry_poll=lambda limit: (remaining.append(limit), TraceObservation())[1],
        ).observe()
        self.assertEqual(outcome.termination, ObservationTermination.TIMEOUT)
        self.assertEqual(outcome.polls, 1)
        self.assertEqual(remaining, [0.09999999999999432])

    def test_passive_telemetry_callback_is_polled_before_evidence_and_failure_stops_fail_closed(self):
        calls = []
        outcome = ObservationMonitor(
            ulog_readiness=Callback(ReadinessObservation(False)), gazebo_readiness=Callback(ReadinessObservation(False)),
            ulog_trace=Callback(TraceObservation()), gazebo_trace=Callback(TraceObservation()), max_polls=1,
            passive_telemetry_poll=lambda _remaining: (calls.append("read-only"), TraceObservation())[1],
        ).observe()
        self.assertEqual(calls, ["read-only"])
        self.assertEqual(outcome.termination, ObservationTermination.TIMEOUT)

        failed = ObservationMonitor(
            ulog_readiness=Callback(ReadinessObservation(False)), gazebo_readiness=Callback(ReadinessObservation(False)),
            ulog_trace=Callback(TraceObservation()), gazebo_trace=Callback(TraceObservation()), max_polls=1,
            passive_telemetry_poll=lambda _remaining: (_ for _ in ()).throw(RuntimeError("receive failed")),
        ).observe()
        self.assertEqual(failed.termination, ObservationTermination.CALLBACK_ERROR)


if __name__ == "__main__":
    unittest.main()
