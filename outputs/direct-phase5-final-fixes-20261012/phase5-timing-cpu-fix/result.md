# Phase5 timing and CPU repair

Bridge guidance and status callbacks now serialize socket/cache/adapter access with a per-node lock. Monotonic time is sampled after acquiring that lock, so an earlier callback cannot compute age against a status written by a later callback. Status and operator snapshots share the protected observation. Negative-age rejection remains intact; no age clamping or TTL widening is used.

Phase5 configures three intra-op and one inter-op Torch threads after verified handoff and before importing the preserved inference implementation. Those counts match Phase3. Only Phase5 process configuration changes; the vision algorithm, checkpoint, dimensions and validity thresholds stay unchanged. No new CPU affinity is imposed.

Validation: 31 targeted regression tests passed; gate suite separately run; catkin build exit 0; XML parse and git diff --check passed. The real best.pt model was probed offline on six synthetic blank images; timings in model-probe.json. This is not in-flight inference or steering acceptance.

Remaining physical window: latest flight first crossed the side boundary at 160.344s; landed was reported at 161.336s. Improving valid post-landed evidence cannot retroactively prevent that earlier departure. Prelanding neutral remains unchanged and visual authority is never granted before landed. No guessed contact detector, alternate visual authority or native steering override was added. A next user-run flight must verify timing and expose any remaining pre-confirmation directional defect; actual contact/steering dynamics remain unresolved.
