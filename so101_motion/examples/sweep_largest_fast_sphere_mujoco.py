#!/usr/bin/env python3
"""Run the largest and fastest fully verified SO-101 sphere sweep in MuJoCo.

This launcher selects the bounded 45 mm-radius, 100 mm/s simulation profile.
It never opens a robot serial port. Additional viewer options such as
``--viewer`` and ``--hold-seconds`` are forwarded to the base sphere demo.
"""

from __future__ import annotations

import sys

from sweep_sphere_circles_mujoco import main


FAST_LARGE_PROFILE_ARGUMENTS = [
    "--radius-mm",
    "45",
    "--center-x-offset-mm",
    "15",
    "--cartesian-speed-mm-s",
    "100",
    "--max-joint-speed-deg-s",
    "70",
    "--max-joint-acceleration-deg-s2",
    "250",
    "--rings",
    "5",
    "--points-per-circle",
    "16",
]


if __name__ == "__main__":
    raise SystemExit(main([*FAST_LARGE_PROFILE_ARGUMENTS, *sys.argv[1:]]))
