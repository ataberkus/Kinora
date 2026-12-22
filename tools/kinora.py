#!/usr/bin/env python3
"""Builds and renders Kinora films. Needs a C++20 compiler (g++ 11+, clang++ 14+); ffmpeg for .mp4.

  kinora.py film.cpp [render options]     build and render, e.g.  kinora.py film.cpp -o film.mp4 --draft
  kinora.py new film.cpp [--3d|--motion]  start from a template
  kinora.py build film.cpp [-o program]   only build
  kinora.py doctor                        check the machine

Render options are those of the film itself: kinora.py film.cpp --help
"""
import hashlib, os, platform, shutil, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CACHE = Path(os.environ.get("KINORA_CACHE") or Path.home() / ".cache" / "kinora")
EXE = ".exe" if os.name == "nt" else ""


def compiler():
    for c in filter(None, [os.environ.get("CXX"), "g++", "clang++", "c++"]):
        if shutil.which(c):
            return c
    sys.exit("No C++ compiler found. Install g++ or clang++, or build with CMake (see README.md).")


def flags():
    f = ["-std=c++20", "-O3", "-ffast-math", "-fno-finite-math-only", f"-I{ROOT / 'include'}"]
    # Apple's compiler has no -march=native on ARM; the default already targets the chip.
    if not (sys.platform == "darwin" and platform.machine() == "arm64"):
        f.append("-march=native")
    return f + os.environ.get("KINORA_CXXFLAGS", "").split()


def run(cmd):
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode:
        sys.stderr.write(r.stderr or r.stdout)
        raise SystemExit(f"\nerror: the compiler stopped at {Path(cmd[-1]).name if cmd[-1].endswith('.cpp') else 'linking'}")


def digest(paths, extra):
    h = hashlib.sha256(repr(extra).encode())
    for p in sorted(paths):
        h.update(p.name.encode() + p.read_bytes())
    return h.hexdigest()[:16]


def cpu():
    try:
        return next(l for l in open("/proc/cpuinfo") if l.startswith("flags"))
    except (OSError, StopIteration):
        return platform.processor() + platform.machine()


def library(cxx):
    """Compiles the engine once per machine and engine version."""
    src = sorted((ROOT / "src").glob("*.cpp"))
    heads = [*(ROOT / "include" / "kinora").glob("*.h"), *(ROOT / "src").glob("*.h")]
    version = subprocess.run([cxx, "--version"], capture_output=True, text=True).stdout.split("\n")[0]
    key = digest([*src, *heads], [cxx, version, flags(), cpu(), str(ROOT)])
    out = CACHE / key
    if (out / "done").exists():
        return out
    out.mkdir(parents=True, exist_ok=True)
    print("building the engine (once)...", file=sys.stderr)
    base = [cxx, *flags(), f"-I{ROOT / 'third_party'}", f'-DKINORA_ASSET_DIR="{(ROOT / "assets").as_posix()}"', "-c"]
    with ThreadPoolExecutor(max(1, os.cpu_count() or 1)) as ex:
        list(ex.map(lambda s: run([*base, "-o", str(out / (s.stem + ".o")), str(s)]), src))
    (out / "done").touch()
    return out


def build(film, target=None):
    film = Path(film)
    if not film.exists():
        sys.exit(f"error: no such file: {film}")
    cxx = compiler()
    lib = library(cxx)
    near = [film, *film.resolve().parent.glob("*.h")]
    exe = Path(target) if target else CACHE / "films" / f"{film.stem}-{digest(near, [lib.name, str(film.resolve())])}{EXE}"
    if target or not exe.exists():
        exe.parent.mkdir(parents=True, exist_ok=True)
        # Finished under another name: a second kinora on the same film must not start a half-written program.
        tmp = exe.with_name(f"{exe.name}.{os.getpid()}.tmp{EXE}")
        run([cxx, *flags(), "-Wall", "-o", str(tmp), str(film), *map(str, sorted(lib.glob("*.o"))), "-pthread"])
        os.replace(tmp, exe)
    return exe


def main():
    a = sys.argv[1:]
    if not a or a[0] in ("-h", "--help"):
        print(__doc__)
        return 0
    if a[0] == "doctor":
        cxx = compiler()
        print("compiler ", subprocess.run([cxx, "--version"], capture_output=True, text=True).stdout.split("\n")[0])
        ff = os.environ.get("KINORA_FFMPEG") or shutil.which("ffmpeg")
        print("ffmpeg   ", ff or "not found: films are written as .avi until it is installed")
        print("cores    ", os.cpu_count())
        return 0
    if a[0] == "new":
        names = [x for x in a[1:] if not x.startswith("-")]
        if not names:
            sys.exit("usage: kinora.py new film.cpp [--3d|--motion]")
        dst = Path(names[0])
        if dst.exists():
            sys.exit(f"error: {dst} already exists")
        kind = "3d" if "--3d" in a else "motion" if "--motion" in a else "basic"
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(ROOT / "templates" / f"{kind}.cpp", dst)
        print(dst)
        return 0
    if a[0] == "build":
        if len(a) < 2:
            sys.exit("usage: kinora.py build film.cpp [-o program]")
        out = a[a.index("-o") + 1] if "-o" in a[:-1] else Path(a[1]).stem + EXE
        print(build(a[1], out))
        return 0
    if a[0] == "render":
        a = a[1:]
    if not a:
        sys.exit("usage: kinora.py film.cpp [render options]")
    return subprocess.run([str(build(a[0]).resolve()), *a[1:]]).returncode


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
