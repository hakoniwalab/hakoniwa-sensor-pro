#!/usr/bin/env python3
"""The binary set carries no path of the machine it was built on.

1. No file of the binary set contains a home-directory or Homebrew path (/Users/, /home/, /opt/homebrew,
   C:/Users/ or C:\\Users\\ on Windows).
2. The shared libraries (the external sensor plugin and hakoniwa_sensor_pro) have no run-time search path
   (macOS LC_RPATH, Linux RPATH/RUNPATH; a Windows DLL has none): the host supplies the Hakoniwa, MuJoCo and GLFW libraries.

    python3 no_build_paths.py <binary set>
"""
import platform
import re
import subprocess
import sys
from pathlib import Path

BUILD_PATH = re.compile(rb"/Users/|/home/|/opt/homebrew|[A-Za-z]:\\Users\\")


def main():
    dist = Path(sys.argv[1])
    failures = 0
    for f in sorted(p for p in dist.rglob("*") if p.is_file()):
        hits = sorted({m.group(0).decode() for m in BUILD_PATH.finditer(f.read_bytes())})
        if hits:
            print(f"FAIL: {f.relative_to(dist)} contains {hits}")
            failures += 1
    suffix = "dll" if platform.system() == "Windows" else "so"
    for name in ("hakoniwa_mujoco_sensors_plugin", "hakoniwa_sensor_pro"):
        library = dist / "lib" / f"{name}.{suffix}"
        if platform.system() == "Windows":
            rpath = False  # a DLL carries no search path; Windows finds its DLLs beside the program or on PATH
        elif platform.system() == "Darwin":
            out = subprocess.run(["otool", "-l", str(library)], check=True, capture_output=True, text=True).stdout
            rpath = "LC_RPATH" in out
        else:
            out = subprocess.run(["readelf", "-d", str(library)], check=True, capture_output=True, text=True).stdout
            rpath = "RPATH" in out or "RUNPATH" in out
        print(f"{library.name}: run-time search path {'present' if rpath else 'none'}")
        if rpath:
            failures += 1
    print("PASS" if failures == 0 else f"FAIL: {failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
