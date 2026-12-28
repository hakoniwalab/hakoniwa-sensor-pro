#!/usr/bin/env python3
"""Build the binary set from the private sources at the revisions in config/sources.json.

The sources are exported from the checkouts' git objects at those revisions (git archive), so the
checkouts may be on any branch and need not be clean. The result is
dist/<platform>/ with lib/, include/ and MANIFEST.json (sources, toolchain, sha256 of every file),
the contents of one release archive.

    python3 tools/build-binaries.py --hakoniwa-prefix <Hakoniwa install> --mujoco-root <MuJoCo>
"""
import argparse
import hashlib
import json
import os
import platform
import re
import shutil
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
WINDOWS = sys.platform == "win32"


def static_library(name):
    return f"{name}.lib" if WINDOWS else f"lib{name}.a"


PLUGIN = "hakoniwa_mujoco_sensors_plugin." + ("dll" if WINDOWS else "so")
IMPLEMENTATION = "hakoniwa_sensor_pro." + ("dll" if WINDOWS else "so")
# Windows without long paths (LongPathsEnabled) opens no path over 259 characters, and cl opens an include
# as <directory of the including file>/<"../.." path as written>. The build tree uses short names there.
MAX_PATH = 259
EXPORT_DIR = "s" if WINDOWS else "sources"
EXPORT_NAMES = {"sensors-pro": "p", "sensor-adapter": "a"} if WINDOWS else {}
CMAKE_DIR = "c" if WINDOWS else "cmake"
# The longest object directory CMake makes: <cmake>/CMakeFiles/<target>.dir/ (the longest target name, with room).
OBJECT_DIR = "CMakeFiles/hakoniwa_mujoco_sensors_plugin_core.dir/"
INCLUDE = re.compile(r'^\s*#\s*include\s*"([^"]*)"', re.M)


def export_dir(build, name):
    return Path(build) / EXPORT_DIR / EXPORT_NAMES.get(name, name)


def longest_build_path(build, sources):
    """The longest path the build opens, from the files at the pinned revisions (git ls-tree / git grep):
    an exported file, its object file, and a quoted relative include joined to the including file's directory."""
    longest = (0, "")
    for name, s in sources.items():
        checkout = (ROOT / s["checkout"]).resolve()
        root = str(export_dir(build, name))
        files = git(checkout, "ls-tree", "-r", "--name-only", s["revision"]).splitlines()
        candidates = [f"{root}/{f}" for f in files]
        if name == "sensors-pro":
            cmake = str(Path(build) / CMAKE_DIR)
            candidates += [f"{cmake}/{OBJECT_DIR}{f}.obj" for f in files if f.endswith((".c", ".cpp"))]
        found = subprocess.run(["git", "-C", str(checkout), "grep", "-E", r'#[[:space:]]*include[[:space:]]*"\.\./',
                                s["revision"]], capture_output=True, text=True).stdout
        for line in found.splitlines():
            _, path, text = line.split(":", 2)
            m = INCLUDE.match(text)
            if m:
                candidates.append(f"{root}/{path.rsplit('/', 1)[0]}/{m.group(1)}")
        longest = max([longest] + [(len(c), c) for c in candidates])
    return longest


def check_path_length(build, sources):
    """Windows: stop before the build when a path would pass MAX_PATH, and say what to do."""
    if not WINDOWS:
        return
    length, path = longest_build_path(build, sources)
    print(f"longest build path: {length} characters (Windows limit {MAX_PATH} without long paths)")
    if length > MAX_PATH:
        sys.exit(f"the build would open a path of {length} characters, over the Windows limit of {MAX_PATH}:\n  {path}\n"
                 f"Shorten the workspace root by {length - MAX_PATH} characters or more (move the checkouts to a shorter "
                 "folder), or enable long paths (LongPathsEnabled; needs an administrator).")

LIBRARIES = [
    static_library("hakoniwa_mujoco_sensors_adapters"),   # joint, force-torque, LiDAR, rangefinder, depth and RGB cameras
    static_library("hakoniwa_imu_gnss_sensor_adapters"),  # IMU, magnetometer, barometer, GNSS
    static_library("hakoniwa_imu_gnss_sensor_models"),
    static_library("hakoniwa_mujoco_sensors_mujoco"),     # MuJoCo ray caster, wrench and joint sources
    static_library("hakoniwa_mujoco_sensors_renderer"),   # MuJoCo image renderer (cameras)
    PLUGIN,                                               # external sensor plugin (C boundary)
    IMPLEMENTATION,                                       # the implementation, opened by its name "hakoniwa"
]



def run(cmd, **kw):
    print("+", " ".join(str(c) for c in cmd), flush=True)
    subprocess.run([str(c) for c in cmd], check=True, **kw)


def git(checkout, *args):
    return subprocess.run(["git", "-C", str(checkout), *args], check=True,
                          capture_output=True, text=True).stdout.strip()


def platform_name():
    system = {"Darwin": "macos", "Linux": "linux", "Windows": "windows"}[platform.system()]
    machine = platform.machine().lower().replace("x86_64", "x64").replace("amd64", "x64").replace("aarch64", "arm64")
    return f"{system}-{machine}"


def strip_build_paths(plugin):
    """A shipped shared library must not carry this machine's library paths: no rpath, and its libraries found by name.

    macOS: delete every LC_RPATH, refer to GLFW as @rpath/libglfw.3.dylib, re-sign (ad hoc).
    Linux: CMAKE_SKIP_RPATH leaves no RPATH/RUNPATH; checked here.
    Windows: a DLL has no search path; its DLLs are found beside the program or on PATH.
    """
    if platform.system() == "Darwin":
        out = subprocess.run(["otool", "-l", str(plugin)], check=True, capture_output=True, text=True).stdout
        lines = out.splitlines()
        rpaths = [lines[i + 2].split()[1] for i, l in enumerate(lines) if "LC_RPATH" in l]
        for r in rpaths:
            run(["install_name_tool", "-delete_rpath", r, plugin])
        deps = subprocess.run(["otool", "-L", str(plugin)], check=True, capture_output=True, text=True).stdout
        for line in deps.splitlines()[1:]:
            path = line.strip().split(" (")[0]
            if "libglfw" in path and not path.startswith("@rpath/"):
                run(["install_name_tool", "-change", path, "@rpath/" + Path(path).name, plugin])
        run(["codesign", "--force", "--sign", "-", plugin])
    elif platform.system() == "Linux":
        out = subprocess.run(["readelf", "-d", str(plugin)], check=True, capture_output=True, text=True).stdout
        if "RPATH" in out or "RUNPATH" in out:
            sys.exit(f"{plugin} carries an RPATH/RUNPATH: " + " ".join(l for l in out.splitlines() if "PATH" in l))


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def dumpbin(*args):
    return subprocess.run(["dumpbin", "/nologo", *map(str, args)], capture_output=True, text=True, check=True).stdout


def needed_libraries(library):
    """The shared libraries a shared library names, read from the binary."""
    if WINDOWS:
        lines = dumpbin("/dependents", library).splitlines()
        start = next(i for i, line in enumerate(lines) if "has the following dependencies" in line)
        needed = []
        for line in lines[start + 1:]:
            if line.strip().lower().endswith(".dll"):
                needed.append(line.strip())
            elif needed and not line.strip():
                break
        return needed
    if sys.platform == "darwin":
        lines = subprocess.run(["otool", "-L", str(library)], capture_output=True, text=True, check=True).stdout.splitlines()[1:]
        return [line.strip().split(" (")[0] for line in lines if line.strip()]
    out = subprocess.run(["readelf", "-d", str(library)], capture_output=True, text=True, check=True).stdout
    return [line.split("[", 1)[1].rstrip("]") for line in out.splitlines() if "(NEEDED)" in line]


def implementation_dependencies(library):
    return {
        "shared_libraries": needed_libraries(library),
        "notes": [
            "Loading it needs MuJoCo of toolchain.mujoco_version, because its ray caster uses MuJoCo; it needs no "
            "Hakoniwa core, GLFW or OpenGL. It carries no search path, the host supplies the library directories.",
            "The host must be built with the same C++ standard library and settings: the loader of "
            "hakoniwa-sensor-adapter compares them and refuses the library when they differ.",
        ],
    }


def plugin_dependencies(plugin):
    """What the plugin needs at load time, read from the binary: the shared libraries it names and the Hakoniwa
    core functions it imports. PDU and services call the core only when the host passes pdu_config_path or
    service_config_dir; the library must still be found to load the plugin."""
    if WINDOWS:
        # The Windows Hakoniwa core is static (assets.lib, conductor.lib, hako.lib): the plugin contains it and
        # imports no core function; it names the DLLs it needs (dumpbin /dependents).
        needed = needed_libraries(plugin)
        return {
            "shared_libraries": needed,
            "hakoniwa_core_functions": [],
            "notes": [
                "Loading the plugin needs MuJoCo of toolchain.mujoco_version (mujoco.dll), GLFW 3.3 or later "
                "(glfw3.dll) and OpenGL; the host puts their directories on PATH or beside the program.",
                "The Windows Hakoniwa core is a static library linked into the plugin: no Hakoniwa core DLL is "
                "needed, and the host must use the same core version for PDU output and services (shared memory).",
                "The static libraries in lib/ need no Hakoniwa core; the MuJoCo parts need MuJoCo.",
            ],
        }
    needed = needed_libraries(plugin)
    undefined = subprocess.run(["nm", "-u", str(plugin)], capture_output=True, text=True, check=True).stdout.split()
    hako = sorted({u.lstrip("_").split("@")[0] for u in undefined if u.lstrip("_").startswith("hako_")})
    return {
        "shared_libraries": needed,
        "hakoniwa_core_functions": hako,
        "notes": [
            "Loading the plugin needs the Hakoniwa core library (libassets) whose functions are listed here, "
            "MuJoCo of toolchain.mujoco_version, GLFW 3.3 or later and OpenGL; the plugin carries no search path, "
            "the host supplies the library directories.",
            "PDU output and services call the Hakoniwa core only when the host passes pdu_config_path or "
            "service_config_dir; without them no core function is called.",
            "The static libraries in lib/ need no Hakoniwa core; the MuJoCo parts need MuJoCo.",
        ],
    }


CORE_RECEIPT = "share/hakoniwa/receipts/hakoniwa-core-pro.yaml"


def hakoniwa_core(prefix):
    """The Hakoniwa core the plugin is built against, from the install receipt the Foundation writes:
    component, version, source revision and build limits (the limits size the shared memory, so a host's core
    must have the same ones to share it with the plugin). The receipt is plain two-level YAML."""
    receipt = Path(prefix) / CORE_RECEIPT
    if not receipt.is_file():
        sys.exit(f"no Hakoniwa core receipt {receipt}: build against a Foundation install (it records the core it built)")
    sections, section = {}, None
    for line in receipt.read_text(encoding="utf-8").splitlines():
        if not line.strip() or line.lstrip().startswith(("#", "-")):
            continue
        key, _, value = line.strip().partition(":")
        value = value.strip().strip('"')
        if not line.startswith(" "):
            section = key
            if value:
                sections[key] = value
        elif section and line.startswith("  ") and not line.startswith("   ") and value:
            sections.setdefault(section, {})[key] = int(value) if value.isdigit() else value
    component = sections.get("component", {})
    if not component.get("version") or not component.get("source_revision"):
        sys.exit(f"{receipt}: no component version or source_revision")
    return {"component": component.get("id"), "version": str(component["version"]),
            "revision": component["source_revision"], "build_limits": sections.get("build_limits", {})}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hakoniwa-prefix", required=True, help="Hakoniwa (core) install prefix, for the plugin")
    ap.add_argument("--mujoco-root", required=True, help="MuJoCo release directory (include/, lib/)")
    ap.add_argument("--mujoco-library", help="MuJoCo library file (default: found under --mujoco-root/lib)")
    ap.add_argument("--build-dir", default=str(ROOT / "build/binaries"))
    ap.add_argument("--dist-dir", default=str(ROOT / "dist"), help="where dist/<platform>/ is written")
    args = ap.parse_args()

    sources = {n: s for n, s in json.loads((ROOT / "config/sources.json").read_text())["sources"].items()
               if n in ("sensors-pro", "sensor-adapter")}
    # The sources are exported from the git objects at the pinned revisions into an empty directory
    # (git archive), so neither uncommitted changes nor untracked files of the checkouts reach the build.
    build = Path(args.build_dir).resolve()
    check_path_length(build, sources)
    if build.exists():
        shutil.rmtree(build)
    exported = {}
    for name, s in sources.items():
        checkout = (ROOT / s["checkout"]).resolve()
        git(checkout, "cat-file", "-e", s["revision"] + "^{commit}")
        target = export_dir(build, name)
        target.mkdir(parents=True)
        archive = subprocess.run(["git", "-C", str(checkout), "archive", s["revision"]], check=True, capture_output=True).stdout
        subprocess.run(["tar", "-x", "-C", str(target)], input=archive, check=True)
        exported[name] = target
        print(f"{name}: {s['revision']} -> {target}")

    # The copied tests and headers must be those of the same revisions.
    if subprocess.run([sys.executable, str(ROOT / "tools/sync.py"), "--check"]).returncode != 0:
        sys.exit("files copied by tools/sync.py differ from the sources at the pinned revisions; run tools/sync.py")

    mujoco_root = Path(args.mujoco_root).resolve()
    mujoco_version = (ROOT / "MUJOCO_VERSION.txt").read_text().strip()
    mujoco_lib = Path(args.mujoco_library) if args.mujoco_library else (mujoco_root / "lib/mujoco.lib" if WINDOWS else next(
        p for p in sorted((mujoco_root / "lib").glob("libmujoco*")) if mujoco_version in p.name))
    # The Windows import library has no version in its name (tools/hako.py checks the header's version).
    if not WINDOWS and mujoco_version not in mujoco_lib.name:
        sys.exit(f"MuJoCo library {mujoco_lib.name} is not version {mujoco_version} (MUJOCO_VERSION.txt)")

    # git inside the exported sources must not find this repository above them.
    os.environ["GIT_CEILING_DIRECTORIES"] = str(build / EXPORT_DIR)
    # Windows: Ninja (single configuration) in the MSVC x64 environment, so the outputs are in build/cmake as elsewhere.
    run(["cmake", "-S", exported["sensors-pro"], "-B", build / CMAKE_DIR, *(["-G", "Ninja"] if WINDOWS else []),
         "-DCMAKE_BUILD_TYPE=Release",
         "-DCMAKE_SKIP_RPATH=ON",  # the host supplies the Hakoniwa, MuJoCo and GLFW libraries
         "-DHAKO_MUJOCO_SENSORS_BUILD_TESTS=OFF",
         f"-DHAKONIWA_SENSOR_ADAPTER_ROOT={exported['sensor-adapter']}",
         f"-DHAKONIWA_INSTALL_PREFIX={Path(args.hakoniwa_prefix).resolve()}",
         f"-DHAKO_MUJOCO_ROOT={mujoco_root}",
         f"-DHAKO_MUJOCO_LIBRARY={mujoco_lib}"])
    run(["cmake", "--build", build / CMAKE_DIR, "-j8"])

    dist = Path(args.dist_dir).resolve() / platform_name()
    if dist.exists():
        shutil.rmtree(dist)
    (dist / "lib").mkdir(parents=True)
    for name in LIBRARIES:
        shutil.copy2(build / CMAKE_DIR / name, dist / "lib" / name)
    strip_build_paths(dist / "lib" / PLUGIN)
    strip_build_paths(dist / "lib" / IMPLEMENTATION)
    shutil.copytree(ROOT / "include", dist / "include")

    files = sorted(p for p in dist.rglob("*") if p.is_file())
    cmake_version = subprocess.run(["cmake", "--version"], capture_output=True, text=True).stdout.splitlines()[0]
    if WINDOWS:  # cl prints its banner on stderr
        compiler = subprocess.run(["cl"], capture_output=True, text=True).stderr.splitlines()[0]
    else:
        compiler = subprocess.run(["c++", "--version"], capture_output=True, text=True).stdout.splitlines()[0]
    manifest = {
        "platform": platform_name(),
        "built": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "sources": {n: {"repository": s["repository"], "revision": s["revision"]} for n, s in sources.items()},
        "toolchain": {"cmake": cmake_version, "compiler": compiler, "build_type": "Release",
                      "mujoco_library": mujoco_lib.name, "mujoco_version": mujoco_version},
        # The core the plugin was built against: on Windows it is linked into the plugin, elsewhere the host loads
        # libassets; PDU output and services share memory with the host's core, which needs the same version.
        "hakoniwa_core": hakoniwa_core(args.hakoniwa_prefix),
        "runtime_dependencies": {f"lib/{PLUGIN}": plugin_dependencies(dist / "lib" / PLUGIN),
                                 f"lib/{IMPLEMENTATION}": implementation_dependencies(dist / "lib" / IMPLEMENTATION)},
        "files": {p.relative_to(dist).as_posix(): sha256(p) for p in files},
    }
    (dist / "MANIFEST.json").write_bytes((json.dumps(manifest, indent=2) + "\n").encode())
    print(f"{dist}: {len(files)} files")


if __name__ == "__main__":
    main()
