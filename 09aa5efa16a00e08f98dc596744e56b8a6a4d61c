# runway_state_estimator

This package turns the existing `runway_vision` scalar observations into a
diagnostic, JSON-encoded `RunwayState`.  It is deliberately an estimator of
observation semantics only: it publishes no actuator command and does not
depend on simulator or vehicle interfaces.

## Contract

`scripts/runway_state.py` is ROS-free and is the source of truth for the
contract.  A state contains:

- signed image/runway-relative `heading_error_deg` and
  `lateral_error_runway_half_width`;
- `quality`, `source`, `freshness`, `stability`, `lateral_stability`, `valid`, and
  `validity_reason`;
- `lateral_edge_risk`, an annotation (`none`, `caution`, `high`, or `unknown`)
  that does not change the validity decision.

Stability evaluates heading direction evidence only. A valid state requires
two consecutive fresh observations with finite heading errors and the same
non-empty source; the first observation is unavailable with
`heading_evidence_unavailable`, and unstable direction evidence is invalid
with `heading_evidence_unstable`. Missing or stale lateral evidence never
changes heading freshness, stability, or validity; it reports an `unknown`
edge risk and `unknown` lateral stability. Stable lateral evidence requires
two fresh, finite, non-zero observations on the same side whose change is
within `stable_lateral_delta_half_width` (default 0.10); it exists only for
the downstream fail-closed Phase 3 edge-recovery authorization.

The signed conventions are explicit: positive heading means the inferred
runway direction is to the right of image center; positive lateral means the
inferred runway center is to the right of image center.  Angles are degrees.

`runway_state_estimation.py` consumes these existing vision topics by default:

- `/runway_vision/interface_valid`
- `/runway_vision/heading_error_deg`
- `/runway_vision/lateral_error_runway_half_width`
- `/runway_vision/confidence`
- `/runway_vision/heading_error_source`
- `/runway_vision/image_age_ms`

Phase 3 explicitly overrides `~image_age_topic` with
`/runway_vision/pipeline_latency_ms`, so its 0.5 s freshness gate includes
queueing, inference, and ROS publication latency. The Phase 2 default above
remains unchanged.

It publishes the complete contract as JSON on `~state` (default
`/runway_state_estimation/state`) plus convenient scalar diagnostics on
`~valid`, `~quality`, `~freshness`, `~stability`, `~lateral_stability`, `~validity_reason`, and
`~lateral_edge_risk`.

Both the node and its ROS-free `runway_state.py` helper are installed into the
package executable directory so the installed node imports the same contract
as the source-tree node.

The pure contract can be tested without ROS:

```bash
python3 -m unittest discover -s tests -p 'test_*.py'
```
