"""The Windows build: Zig (https://ziglang.org) as the C++ compiler, with Ninja; no Visual Studio is needed.

The compiler settings are those of the Hakoniwa core that the binaries are linked with: its install has the
CMake toolchain file. A Foundation built with Zig has it (Business Pack: tools/foundation.py toolchain --zig).
"""
import json
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TOOLCHAIN_FILE = Path("share/hakoniwa/cmake/zig/zig-windows.cmake")
TARGET = "x86_64-windows-gnu"  # the target of the toolchain file

# The licence texts of the parts of Zig that are linked into the binaries, in Zig's library directory.
RUNTIME_LICENSES = {
    "Zig-mingw-w64-COPYING.txt": "libc/mingw/COPYING",
    "Zig-libcxx-LICENSE.txt": "libcxx/LICENSE.TXT",
    "Zig-libcxxabi-LICENSE.txt": "libcxxabi/LICENSE.TXT",
    "Zig-libunwind-LICENSE.txt": "libunwind/LICENSE.TXT",
}


def toolchain_file(hakoniwa_prefix):
    path = Path(hakoniwa_prefix).resolve() / TOOLCHAIN_FILE
    if not path.is_file():
        sys.exit(f"{path} is missing: on Windows the binaries are built and tested with a Hakoniwa core "
                 "that was built with Zig")
    return path


def cmake_arguments(hakoniwa_prefix, *prefixes):
    """The CMake arguments that select Zig; prefixes are searched for packages, before the Hakoniwa install."""
    search = ";".join(Path(p).resolve().as_posix() for p in (*prefixes, hakoniwa_prefix))
    return ["-G", "Ninja", f"-DCMAKE_TOOLCHAIN_FILE={toolchain_file(hakoniwa_prefix).as_posix()}",
            f"-DZIG_DEF_PYTHON={Path(sys.executable).as_posix()}", f"-DCMAKE_PREFIX_PATH={search}"]


def build_dependencies(hakoniwa_prefix, directory):
    """GLFW and GoogleTest (tools/windows/CMakeLists.txt) in directory/install, built once."""
    directory = Path(directory).resolve()
    install = directory / "install"
    done = directory / "done.txt"
    wanted = (ROOT / "tools/windows/CMakeLists.txt").read_text(encoding="utf-8") + compiler()
    if done.is_file() and done.read_text(encoding="utf-8") == wanted:
        return install
    for command in (["cmake", "-S", ROOT / "tools/windows", "-B", directory / "build", "-DCMAKE_BUILD_TYPE=Release",
                     f"-DCMAKE_INSTALL_PREFIX={install.as_posix()}", *cmake_arguments(hakoniwa_prefix)],
                    ["cmake", "--build", directory / "build", "-j8"],
                    ["cmake", "--install", directory / "build"]):
        print("+", " ".join(str(c) for c in command), flush=True)
        subprocess.run([str(c) for c in command], check=True)
    done.write_text(wanted, encoding="utf-8")
    return install


def compiler():
    version = subprocess.run(["zig", "version"], check=True, capture_output=True, text=True).stdout.strip()
    return f"Zig {version} ({TARGET}, libc++)"


def library_directory():
    text = subprocess.run(["zig", "env"], check=True, capture_output=True, text=True, cwd=ROOT).stdout
    match = re.search(r'lib_dir"?\s*[:=]\s*("(?:[^"\\]|\\.)*")', text)
    if match is None:
        sys.exit("zig env does not tell lib_dir")
    return (ROOT / json.loads(match.group(1))).resolve()  # Zig may answer with a relative path


def source_notices(root):
    """Each different comment with a copyright line in the C sources below root."""
    notices = {}
    for path in sorted(root.rglob("*")):
        if path.suffix.lower() not in {".c", ".h", ".s"}:
            continue
        text = path.read_text(encoding="utf-8", errors="replace")
        for comment in re.findall(r"/\*.*?\*/|(?:^[ \t]*//[^\n]*\n)+", text, flags=re.DOTALL | re.MULTILINE):
            if re.search(r"copyright", comment, flags=re.IGNORECASE):
                notices.setdefault(comment.strip(), path.relative_to(root).as_posix())
    return "\n".join(f"{name}:\n\n{comment}\n" for comment, name in notices.items())


def write_licenses(directory):
    """The licence texts of Zig and of its run-time parts, for the release archive."""
    library = library_directory()
    sources = {"Zig-LICENSE.txt": library.parent / "LICENSE",
               **{name: library / relative for name, relative in RUNTIME_LICENSES.items()}}
    missing = [str(p) for p in sources.values() if not p.is_file()]
    # Parts of the C runtime have notices of their own, in their sources only.
    notices = source_notices(library / "libc/mingw")
    if missing or not notices:
        sys.exit(f"licence texts of Zig not found: {missing or library / 'libc/mingw'}")
    directory.mkdir(parents=True, exist_ok=True)
    for name, path in sources.items():
        (directory / name).write_bytes(path.read_text(encoding="utf-8").encode())
    (directory / "Zig-mingw-w64-NOTICES.txt").write_bytes(notices.encode())
