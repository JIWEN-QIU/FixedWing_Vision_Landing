#!/usr/bin/env python3
"""Retired unsafe automation entry point.

The former script used broad process killing, a visual ROS launch, and runtime
mission geometry.  It is intentionally non-operational.  Use
``scripts/native_sdf_recovery_run.py`` only after the G1/G2 contract gates pass.
"""

import sys


def main() -> int:
    print(
        "auto_sitl_test.py is retired: use scripts/native_sdf_recovery_run.py "
        "after the native-SDF recovery static gates pass.",
        file=sys.stderr,
    )
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
