# Bounded PX4 heading preparation repair

Prepare the current-flight captured PX4 heading on the existing final LAND wheel publish, after airborne has actually been observed, with matching fresh target/session/mission, fresh detector/position/attitude and unchanged registry/token/consumer gates. Before landed use heading only, not cross-track correction; do not integrate wheel error across airborne cycles. After landed keep the locked-line algorithm and existing stop/disarm policy. Vision admission, Phase3 visual behavior, global detector, yaw/rudder and throttle paths unchanged. No simulation launch.

This closes a known control gap; it does not establish the cause of the prior ground yaw excursion. Test pure policy and actual wheel consumer, protected hashes, diff checks, firmware compile.
