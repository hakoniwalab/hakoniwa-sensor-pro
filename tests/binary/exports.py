#!/usr/bin/env python3
"""The shared libraries show their entry points and nothing else.

A name that is visible by mistake can clash with the host's or another library's, and shows the inside of
the implementation.

    python3 exports.py <binary set>
"""
import platform
import subprocess
import sys
from pathlib import Path

EXPECTED = {
    "hakoniwa_mujoco_sensors_plugin": {"hako_external_sensor_plugin_v1"},
    "hakoniwa_sensor_pro": {"hako_sensor_adapter_implementation_hakoniwa", "hako_sensor_adapter_abi_hakoniwa",
                            "hako_ray_caster_provider_hakoniwa", "hako_sensor_host_model_hakoniwa"},
}


def output(*command):
    return subprocess.run([str(c) for c in command], check=True, capture_output=True, text=True).stdout


def exports(library):
    system = platform.system()
    if system == "Windows":
        # dumpbin /exports: "<ordinal> <hint> <RVA> <name>" lines
        words = [line.split() for line in output("dumpbin", "/nologo", "/exports", library).splitlines()]
        return {w[3] for w in words if len(w) >= 4 and w[0].isdigit() and len(w[2]) == 8}
    if system == "Darwin":
        return {line.split()[-1][1:] for line in output("nm", "-gU", library).splitlines() if line.split()}
    names = [line.split()[-1] for line in output("nm", "-D", "--defined-only", library).splitlines() if line.split()]
    return {name.split("@")[0] for name in names}


def main():
    dist = Path(sys.argv[1])
    suffix = "dll" if platform.system() == "Windows" else "so"
    failures = 0
    for name, expected in EXPECTED.items():
        found = exports(dist / "lib" / f"{name}.{suffix}")
        extra, missing = sorted(found - expected), sorted(expected - found)
        print(f"{name}: {len(found)} exported")
        if extra or missing:
            print(f"FAIL: {name}: not expected {extra[:10]} ({len(extra)}), missing {missing}")
            failures += 1
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
