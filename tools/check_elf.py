"""Inspect ELF requirements (not exported versions) with host binutils, including cross builds."""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import re
import subprocess

MACHINES = {62: "x86_64", 183: "aarch64"}
UVC = "libuvc.so"
READER = "collector-serial-reader"
GUARDS = {"rv_guard_attach", "rv_guard_attach_hz", "rv_guard_size"}


def readelf(path: Path, *options: str) -> str:
    return subprocess.check_output(["readelf", "-W", *options, str(path)], text=True,
                                   env={**os.environ, "LC_ALL": "C"})


def machine(path: Path) -> str | None:
    with path.open("rb") as stream:
        header = stream.read(20)
    if not header.startswith(b"\x7fELF"):
        return None
    if len(header) < 20:
        raise ValueError(f"truncated ELF header: {path}")
    return MACHINES.get(int.from_bytes(header[18:20], "little" if header[5] == 1 else "big"), "other")


def scan(root: Path):
    for path in sorted(root.rglob("*")):
        if path.is_file():
            arch = machine(path)
            if arch:
                yield path, arch


def requirements(path: Path) -> dict[str, tuple[int, ...]]:
    needs = readelf(path, "--version-info").partition("Version needs section")[2]
    versions = {}
    for tag in ("GLIBC", "GLIBCXX"):
        matches = re.findall(r"\bName: " + tag + r"_(\d+(?:\.\d+)*)\b", needs)
        versions[tag] = max((tuple(map(int, value.split("."))) for value in matches), default=())
    return versions


def check(path: Path, arch: str, ceiling=(2, 28), cxx_ceiling=(3, 4, 28)):
    if machine(path) != arch:
        raise ValueError(f"{path}: expected {arch} ELF")
    versions = requirements(path)
    native = path.name in {UVC, READER}
    limits = {"GLIBC": (2, 17) if native else ceiling, "GLIBCXX": cxx_ceiling}
    if native and not versions["GLIBC"]:
        raise ValueError(f"{path}: no glibc version needs")
    for tag, version in versions.items():
        if version > limits[tag]:
            raise ValueError(f"{path}: {tag} {version} exceeds {limits[tag]}")
    if path.name == UVC:
        needed = readelf(path, "--dynamic")
        if not re.search(r"\(NEEDED\).*\[libpthread\.so\.0\]", needed):
            raise ValueError(f"{path}: missing DT_NEEDED libpthread.so.0")
        defined = {fields[7] for line in readelf(path, "--dyn-syms").splitlines()
                   if len(fields := line.split()) >= 8 and fields[4] == "GLOBAL"
                   and fields[5] == "DEFAULT" and fields[6] != "UND"}
        if GUARDS - defined:
            raise ValueError(f"{path}: missing exports {sorted(GUARDS - defined)}")
    return versions


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path)
    parser.add_argument("--arch", choices=MACHINES.values(), default="x86_64")
    args = parser.parse_args()
    paths = ([args.path] if args.path.is_file() else
             [path for path, arch in scan(args.path) if arch == args.arch])
    if not paths:
        parser.error("no matching ELF files")
    for path in paths:
        versions = check(path, args.arch)
        print(args.arch, path, *(f"{tag}={'.'.join(map(str, value)) or '-'}"
                                 for tag, value in versions.items()))


if __name__ == "__main__":
    main()
