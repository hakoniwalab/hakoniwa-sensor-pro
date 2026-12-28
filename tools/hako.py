#!/usr/bin/env python3
"""Hakoniwa Sensor PRO release operations (Business Pack hako.py contract v1.1).

    python tools/hako.py <doctor|configure|build|test|install|smoke|package> [options]

doctor     report what is missing; changes nothing
configure  check the pinned sources, take MuJoCo (config/mujoco.json; downloaded once, SHA-256 checked)
           and record the resolved settings in <build-dir>/configure.json
build      the binary set from the pinned sources (tools/build-binaries.py) in <build-dir>/dist/<platform>
test       the release tests against that binary set (tools/run-tests.py); --update-repository writes
           results/<platform>.json, docs/traceability.md and the README status (maintainers)
install    copy the binary set to <install-dir>/share/hakoniwa-sensor-pro/dist/<platform> and name it in
           <install-dir>/share/hakoniwa-sensor-pro/installed.json
smoke      load the installed shared libraries (the external sensor plugin and the implementation) and
           find their entries, with the Hakoniwa core, MuJoCo and GLFW found by name as a host would
package    (extension) the release archive of the installed binary set, in
           <install-dir>/share/hakoniwa-sensor-pro/release/ (tools/package.py; needs a passed test record)

Options common to every operation:
  --build-dir DIR        build tree (default build/hako)
  --install-dir DIR      install prefix (default: $HAKONIWA_RECIPE_INSTALL, else build/hako/install)
  --hakoniwa-prefix DIR  Hakoniwa core install (default: $HAKONIWA_FOUNDATION_INSTALL)
  --config FILE          accepted for the contract; this repository is not manifest-driven

The private implementation and the public interface are built at the revisions in config/sources.json,
from the checkouts named there (siblings of this repository by default).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import tempfile
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import zig  # noqa: E402
WINDOWS = sys.platform == "win32"
PLUGIN = "hakoniwa_mujoco_sensors_plugin.dll" if WINDOWS else "hakoniwa_mujoco_sensors_plugin.so"
PLUGIN_ENTRY = "hako_external_sensor_plugin_v1"
IMPLEMENTATION = "hakoniwa_sensor_pro.dll" if WINDOWS else "hakoniwa_sensor_pro.so"
IMPLEMENTATION_ENTRY = "hako_sensor_adapter_implementation_hakoniwa"


class HakoError(RuntimeError):
    pass


def platform_name() -> str:
    system = {"Darwin": "macos", "Linux": "linux", "Windows": "windows"}[platform.system()]
    machine = platform.machine().lower().replace("x86_64", "x64").replace("amd64", "x64").replace("aarch64", "arm64")
    return f"{system}-{machine}"


def run(command: list, *, env: dict[str, str] | None = None) -> None:
    print(">", subprocess.list2cmdline([str(c) for c in command]), flush=True)
    rc = subprocess.run([str(c) for c in command], cwd=ROOT, env=env, check=False).returncode
    if rc != 0:
        raise HakoError(f"{Path(str(command[1])).name if len(command) > 1 else command[0]} failed (exit {rc})")


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


# ---------------------------------------------------------------- settings


def settings(args: argparse.Namespace) -> dict:
    build = Path(args.build_dir).resolve()
    install = args.install_dir or os.environ.get("HAKONIWA_RECIPE_INSTALL") or str(build / "install")
    prefix = args.hakoniwa_prefix or os.environ.get("HAKONIWA_FOUNDATION_INSTALL")
    return {
        "platform": platform_name(),
        "build_dir": build,
        "install_dir": Path(install).resolve(),
        "hakoniwa_prefix": Path(prefix).resolve() if prefix else None,
        "mujoco_version": (ROOT / "MUJOCO_VERSION.txt").read_text(encoding="utf-8").strip(),
    }


def sources() -> dict:
    data = json.loads((ROOT / "config/sources.json").read_text(encoding="utf-8"))["sources"]
    return {n: s for n, s in data.items() if n in ("sensors-pro", "sensor-adapter")}


def mujoco_pin(s: dict) -> dict:
    data = json.loads((ROOT / "config/mujoco.json").read_text(encoding="utf-8"))
    pin = data["platforms"].get(s["platform"])
    if pin is None:
        raise HakoError(f"config/mujoco.json has no MuJoCo package for {s['platform']}")
    package = pin["package"].format(version=s["mujoco_version"])
    return {"package": package, "sha256": pin["sha256"],
            "url": data["url"].format(version=s["mujoco_version"], package=package)}


def mujoco_root(s: dict) -> Path:
    return s["build_dir"] / "mujoco"


def mujoco_header_version(root: Path) -> str | None:
    """The version in include/mujoco/mujoco.h (mjVERSION_HEADER 3016000 is 3.16.0)."""
    header = root / "include/mujoco/mujoco.h"
    if not header.is_file():
        return None
    for line in header.read_text(encoding="utf-8", errors="replace").splitlines():
        words = line.split()
        if len(words) >= 3 and words[:2] == ["#define", "mjVERSION_HEADER"] and words[2].isdigit():
            n = int(words[2])
            return f"{n // 1000000}.{n // 1000 % 1000}.{n % 1000}"
    return None


def mujoco_library(s: dict) -> Path | None:
    lib = mujoco_root(s) / "lib"
    if WINDOWS:
        # The Windows release names its import library without the version (lib/mujoco.lib, bin/mujoco.dll).
        found = lib / "mujoco.lib"
        return found if found.is_file() and mujoco_header_version(mujoco_root(s)) == s["mujoco_version"] else None
    found = [p for p in sorted(lib.glob("*mujoco*")) if s["mujoco_version"] in p.name] if lib.is_dir() else []
    return found[0] if found else None


def recorded(s: dict) -> dict:
    path = s["build_dir"] / "configure.json"
    if not path.is_file():
        raise HakoError(f"{path} is missing; run configure first")
    data = json.loads(path.read_text(encoding="utf-8"))
    for key in ("install_dir", "hakoniwa_prefix"):
        if data[key] != str(s[key]):
            raise HakoError(f"{key} differs from configure ({data[key]} != {s[key]}); run configure again")
    return data


def windows_dependencies(s: dict) -> Path:
    """GLFW and GoogleTest, built with Zig by configure (tools/zig.py)."""
    return s["build_dir"] / "w/install"


def binaries_dir(s: dict) -> Path:
    # Windows: a short name, for its path length limit (tools/build-binaries.py).
    return s["build_dir"] / ("b" if WINDOWS else "binaries")


def dist(s: dict) -> Path:
    return s["build_dir"] / "dist" / s["platform"]


def installed(s: dict) -> Path:
    return s["install_dir"] / "share/hakoniwa-sensor-pro/dist" / s["platform"]


# ---------------------------------------------------------------- doctor


def doctor(s: dict) -> int:
    problems = 0

    def report(ok: bool, label: str, detail: str) -> None:
        nonlocal problems
        print(f"[{'OK' if ok else 'NG'}] {label}: {detail}")
        problems += 0 if ok else 1

    for tool in ("cmake", "git", *(("ninja",) if WINDOWS else ())):
        found = shutil.which(tool)
        report(bool(found), tool, found or "not found on PATH")
    compiler = shutil.which("zig" if WINDOWS else "c++")
    report(bool(compiler), "C++ compiler", compiler or "not found on PATH")
    for name, src in sources().items():
        checkout = (ROOT / src["checkout"]).resolve()
        ok = subprocess.run(["git", "-C", str(checkout), "cat-file", "-e", src["revision"] + "^{commit}"],
                            capture_output=True).returncode == 0
        report(ok, name, f"{checkout} has {src['revision'][:12]}" if ok
               else f"{checkout} lacks {src['revision'][:12]} ({src['repository']})")
    # The tests build the interface from the checkout itself (tests/CMakeLists.txt), so it must be at the pin.
    adapter = sources()["sensor-adapter"]
    checkout = (ROOT / adapter["checkout"]).resolve()
    head = subprocess.run(["git", "-C", str(checkout), "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    report(head == adapter["revision"], "sensor-adapter checkout for the tests",
           f"at {head[:12]}" + ("" if head == adapter["revision"] else f", not {adapter['revision'][:12]}"))
    synced = subprocess.run([sys.executable, str(ROOT / "tools/sync.py"), "--check"],
                            capture_output=True, text=True).returncode == 0
    report(synced, "synced tests and headers", "match the pinned sources" if synced
           else "differ from the pinned sources; run tools/sync.py")
    prefix = s["hakoniwa_prefix"]
    core = sorted((prefix / "lib").glob("*assets*")) if prefix and (prefix / "lib").is_dir() else []
    report(bool(core), "Hakoniwa core", f"{core[0]}" if core
           else f"no assets library under {prefix}/lib" if prefix
           else "give --hakoniwa-prefix or HAKONIWA_FOUNDATION_INSTALL")
    if WINDOWS:
        found = bool(prefix) and (prefix / zig.TOOLCHAIN_FILE).is_file()
        report(found, "Zig settings of the Hakoniwa core", str(prefix / zig.TOOLCHAIN_FILE) if found
               else f"no {zig.TOOLCHAIN_FILE.as_posix()} in the Hakoniwa install: build it with Zig "
                    "(Business Pack: tools/foundation.py toolchain --zig)")
        from importlib import import_module
        binaries = import_module("build-binaries")
        length, path = binaries.longest_build_path(binaries_dir(s), sources())
        report(length <= binaries.MAX_PATH, "path length",
               f"longest build path {length} characters (limit {binaries.MAX_PATH})" if length <= binaries.MAX_PATH
               else f"{length} characters, over {binaries.MAX_PATH}: shorten the workspace root by "
                    f"{length - binaries.MAX_PATH} characters or more, or enable long paths (LongPathsEnabled)")
    lib = mujoco_library(s)
    print(f"[{'OK' if lib else '--'}] MuJoCo {s['mujoco_version']}: "
          + (str(lib) if lib else f"configure takes {mujoco_pin(s)['package']}"))
    return 1 if problems else 0


# ---------------------------------------------------------------- configure


def fetch_mujoco(s: dict) -> None:
    pin = mujoco_pin(s)
    package = s["build_dir"] / "downloads" / pin["package"]
    if not package.is_file() or sha256(package) != pin["sha256"]:
        package.parent.mkdir(parents=True, exist_ok=True)
        print(f"> download {pin['url']}", flush=True)
        temporary = package.with_name(package.name + ".download")
        urllib.request.urlretrieve(pin["url"], temporary)
        os.replace(temporary, package)
    if sha256(package) != pin["sha256"]:
        raise HakoError(f"{package.name}: SHA-256 differs from config/mujoco.json")
    print(f"{package.name}: OK (sha256 {pin['sha256'][:12]}...)")
    target = mujoco_root(s)
    if target.exists():
        shutil.rmtree(target)
    if package.suffix == ".dmg":
        (target / "include/mujoco").mkdir(parents=True)
        (target / "lib").mkdir()
        with tempfile.TemporaryDirectory() as mount:
            run(["hdiutil", "attach", "-nobrowse", "-readonly", "-mountpoint", mount, package])
            try:
                shutil.copytree(Path(mount) / "MuJoCo.app/Contents/Frameworks/MuJoCo.framework",
                                target / "MuJoCo.framework", symlinks=True)
            finally:
                run(["hdiutil", "detach", mount])
        framework = target / "MuJoCo.framework"
        for header in (framework / "Headers").iterdir():
            shutil.copy2(header, target / "include/mujoco" / header.name)
        shutil.copy2(framework / f"Versions/Current/libmujoco.{s['mujoco_version']}.dylib", target / "lib")
    elif package.suffix == ".zip":
        import zipfile
        target.mkdir(parents=True)
        with zipfile.ZipFile(package) as z:
            z.extractall(target)
    else:
        with tempfile.TemporaryDirectory() as tmp:
            run(["tar", "-xzf", package, "-C", tmp])
            shutil.move(str(Path(tmp) / f"mujoco-{s['mujoco_version']}"), target)


def configure(s: dict) -> int:
    if doctor_blocking(s):
        raise HakoError("doctor found blocking problems")
    if mujoco_library(s) is None:
        fetch_mujoco(s)
    if WINDOWS:
        zig.build_dependencies(s["hakoniwa_prefix"], windows_dependencies(s).parent)
    s["build_dir"].mkdir(parents=True, exist_ok=True)
    record = {"platform": s["platform"], "install_dir": str(s["install_dir"]),
              "hakoniwa_prefix": str(s["hakoniwa_prefix"]), "mujoco_root": str(mujoco_root(s)),
              "mujoco_library": str(mujoco_library(s)),
              "sources": {n: src["revision"] for n, src in sources().items()}}
    (s["build_dir"] / "configure.json").write_bytes((json.dumps(record, indent=2) + "\n").encode())
    print(f"[OK] {s['build_dir'] / 'configure.json'}")
    return 0


def doctor_blocking(s: dict) -> bool:
    return doctor(s) != 0


# ---------------------------------------------------------------- build, test, install


def build(s: dict) -> int:
    r = recorded(s)
    if r["sources"] != {n: src["revision"] for n, src in sources().items()}:
        raise HakoError("config/sources.json changed after configure; run configure again")
    run([sys.executable, ROOT / "tools/build-binaries.py", "--hakoniwa-prefix", r["hakoniwa_prefix"],
         "--mujoco-root", r["mujoco_root"], "--mujoco-library", r["mujoco_library"],
         "--build-dir", binaries_dir(s), "--dist-dir", s["build_dir"] / "dist",
         *(["--windows-dependencies", windows_dependencies(s)] if WINDOWS else [])])
    return 0


def test(s: dict, args: argparse.Namespace) -> int:
    r = recorded(s)
    command = [sys.executable, ROOT / "tools/run-tests.py", "--dist", dist(s), "--mujoco-root", r["mujoco_root"],
               "--mujoco-library", r["mujoco_library"], "--hakoniwa-prefix", r["hakoniwa_prefix"]]
    if WINDOWS:
        command += ["--windows-dependencies", windows_dependencies(s)]
    if args.exclude:
        command += ["--exclude", args.exclude]
    if args.update_repository:
        command.append("--update-repository")
    env = os.environ.copy()
    # nlohmann/json for the tests: the Hakoniwa (Foundation) install has it when the host does not.
    env["CMAKE_PREFIX_PATH"] = os.pathsep.join([r["hakoniwa_prefix"]] + ([env["CMAKE_PREFIX_PATH"]]
                                                                         if env.get("CMAKE_PREFIX_PATH") else []))
    run(command, env=env)
    return 0


def install(s: dict) -> int:
    recorded(s)
    source = dist(s)
    if not (source / "MANIFEST.json").is_file():
        raise HakoError(f"{source} has no MANIFEST.json; run build first")
    target = installed(s)
    if target.exists():
        shutil.rmtree(target)
    shutil.copytree(source, target)
    # One platform-independent file names what was installed, for the Recipe's installed artifact.
    manifest = json.loads((target / "MANIFEST.json").read_text(encoding="utf-8"))
    marker = s["install_dir"] / "share/hakoniwa-sensor-pro/installed.json"
    marker.write_bytes((json.dumps({"platform": s["platform"], "dist": str(target), "built": manifest["built"],
                                  "sources": manifest["sources"]}, indent=2) + "\n").encode())
    print(f"[OK] {target}")
    return 0


def library_environment(s: dict) -> dict[str, str]:
    """The plugin carries no search path: the host names the Hakoniwa core, MuJoCo and GLFW directories."""
    env = os.environ.copy()
    root = mujoco_root(s)
    dirs = [str(s["hakoniwa_prefix"] / ("bin" if WINDOWS else "lib")), str(root / ("bin" if WINDOWS else "lib"))]
    if WINDOWS:
        dirs.append(str(windows_dependencies(s) / "bin"))
    if platform.system() == "Darwin":
        dirs.append(str(root))
        brew = shutil.which("brew")
        if brew:
            dirs.append(subprocess.run([brew, "--prefix"], capture_output=True, text=True).stdout.strip() + "/lib")
        key = "DYLD_LIBRARY_PATH"
    else:
        key = "PATH" if WINDOWS else "LD_LIBRARY_PATH"
    env[key] = os.pathsep.join(dirs + ([env[key]] if env.get(key) else []))
    return env


def smoke(s: dict) -> int:
    recorded(s)
    # Windows: winmode=0 lets LoadLibrary find a library's DLLs on PATH, as a host's would.
    load = "ctypes.CDLL(sys.argv[1], winmode=0)" if WINDOWS else "ctypes.CDLL(sys.argv[1])"
    for name, entry in ((PLUGIN, PLUGIN_ENTRY), (IMPLEMENTATION, IMPLEMENTATION_ENTRY)):
        library = installed(s) / "lib" / name
        if not library.is_file():
            raise HakoError(f"{library} is missing; run install first")
        code = f"import ctypes, sys; lib = {load}; getattr(lib, '{entry}'); print('loaded', sys.argv[1])"
        run([sys.executable, "-c", code, library], env=library_environment(s))
        print(f"[OK] {name} loads and exports {entry}")
    return 0


def package(s: dict, args: argparse.Namespace) -> int:
    if not args.version:
        raise HakoError("package needs --version")
    run([sys.executable, ROOT / "tools/package.py", "--version", args.version, "--dist", installed(s),
         "--out-dir", s["install_dir"] / "share/hakoniwa-sensor-pro/release"])
    return 0


# ---------------------------------------------------------------- main


def main() -> int:
    parser = argparse.ArgumentParser(description="Hakoniwa Sensor PRO release operations")
    parser.add_argument("command", choices=("doctor", "configure", "build", "test", "install", "smoke", "package"))
    parser.add_argument("--config", help="accepted for the contract; this repository is not manifest-driven")
    parser.add_argument("--build-dir", default=str(ROOT / "build/hako"))
    parser.add_argument("--install-dir")
    parser.add_argument("--hakoniwa-prefix")
    parser.add_argument("--exclude", help="test: ctest -E regular expression of tests not to run")
    parser.add_argument("--update-repository", action="store_true", help="test: write the repository's records")
    parser.add_argument("--version", help="package: the release version, for example 1.0.0")
    args = parser.parse_args()
    s = settings(args)
    if args.command == "doctor":
        return doctor(s)
    if s["hakoniwa_prefix"] is None:
        raise HakoError("give --hakoniwa-prefix or HAKONIWA_FOUNDATION_INSTALL")
    return {"configure": lambda: configure(s), "build": lambda: build(s), "test": lambda: test(s, args),
            "install": lambda: install(s), "smoke": lambda: smoke(s),
            "package": lambda: package(s, args)}[args.command]()


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except HakoError as exc:
        print(f"[NG] {exc}", file=sys.stderr)
        raise SystemExit(1)
