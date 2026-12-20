#!/usr/bin/env python3
"""Stamps the release version into every place that has to agree on it.

The version lives in three files: `pyproject.toml` (what PyPI sees), `Cargo.toml`'s
`[workspace.package]` (what every crate carries, and what `roadgen.__version__`
reports), and `Cargo.lock` (one entry per workspace crate, which `cargo --locked`
would otherwise reject). Editing them by hand is how they drift, so the workflows
call this instead.

A release is a tag, not a commit: the release workflow works out the next version
from the highest `v*` tag, creates the tag, and stamps that version into the three
files of the checkout it builds from, without committing them. So the files on main
keep whatever version they were last committed with, and anything built from a
commit that is not a release is stamped with a development version instead.

    tools/bump_version.py 0.4.2                      # stamp a release version
    tools/bump_version.py 0.4.3-dev.7                # stamp a development version
    tools/bump_version.py --next minor --from 0.4.2  # print 0.5.0, write nothing
    tools/bump_version.py --dev                      # print 0.4.3-dev.7, write nothing

A development version is `X.Y.Z-dev.N`: the patch after the highest `v*` tag, with N
the number of commits since the last tag reachable from HEAD. Cargo takes it as is;
pyproject.toml gets its PEP 440 spelling, `X.Y.Z.devN`, which sorts the same way
(before `X.Y.Z`). `--dev` reads the tags, so it needs a checkout with full history.

The single line printed to stdout is the version. Nothing else is printed there, so
it can be captured directly.
"""

from __future__ import annotations

import argparse
import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PYPROJECT = ROOT / "pyproject.toml"
CARGO_TOML = ROOT / "Cargo.toml"
CARGO_LOCK = ROOT / "Cargo.lock"

# A release version, and the development version that precedes one.
SEMVER = re.compile(r"(\d+)\.(\d+)\.(\d+)")
DEV = re.compile(r"(\d+\.\d+\.\d+)-dev\.(\d+)")


def workspace_members() -> tuple[str, ...]:
    """The crates of this workspace, by the package name each manifest declares.

    Read from `[workspace] members` rather than from a directory glob, because the
    members are not all under one directory: the integration tests are a member too,
    and a lock entry left behind at the old version is exactly what `cargo --locked`
    refuses to build. Their versions track `workspace.package`, so the lock file's
    entries for exactly these names move together -- and only these, so a dependency
    that happens to share a version number is never touched.
    """
    text = CARGO_TOML.read_text()
    match = re.search(r"(?ms)^\[workspace\].*?^members\s*=\s*\[(.*?)\]", text)
    if match is None:
        raise SystemExit("could not find [workspace] members in Cargo.toml")
    names = []
    for path in re.findall(r'"([^"]+)"', match.group(1)):
        manifest = ROOT / path / "Cargo.toml"
        found = re.search(r'(?m)^\s*name\s*=\s*"([^"]+)"', manifest.read_text())
        if found is None:
            raise SystemExit(f"could not find a package name in {manifest}")
        names.append(found.group(1))
    if not names:
        raise SystemExit("found no workspace members")
    return tuple(names)


def next_version(current: str, level: str) -> str:
    match = SEMVER.fullmatch(current)
    if match is None:
        raise SystemExit(f"expected an X.Y.Z version, got {current!r}")
    major, minor, patch = (int(part) for part in match.groups())
    if level == "major":
        return f"{major + 1}.0.0"
    if level == "minor":
        return f"{major}.{minor + 1}.0"
    return f"{major}.{minor}.{patch + 1}"


def git(*args: str) -> str:
    return subprocess.run(
        ["git", *args], cwd=ROOT, check=True, capture_output=True, text=True
    ).stdout.strip()


def dev_version() -> str:
    """The patch after the highest `v*` tag, `-dev.N` with N commits since the last tag."""
    tags = [t for t in git("tag", "--list", "v*", "--sort=-v:refname").split() if SEMVER.fullmatch(t[1:])]
    if not tags:
        raise SystemExit("no vX.Y.Z tag to derive a development version from (shallow clone?)")
    last = git("describe", "--tags", "--abbrev=0", "--match", "v[0-9]*")
    count = git("rev-list", "--count", f"{last}..HEAD")
    return f"{next_version(tags[0][1:], 'patch')}-dev.{count}"


def pep440(version: str) -> str:
    dev = DEV.fullmatch(version)
    return f"{dev.group(1)}.dev{dev.group(2)}" if dev else version


def set_pyproject(version: str) -> None:
    text = PYPROJECT.read_text()
    text, count = re.subn(
        r'(?m)(^\[project\][^\[]*?^version = )"[^"]+"',
        rf'\g<1>"{pep440(version)}"',
        text,
        count=1,
    )
    if count != 1:
        raise SystemExit("failed to rewrite the version in pyproject.toml")
    PYPROJECT.write_text(text)


def set_cargo_toml(version: str) -> None:
    text = CARGO_TOML.read_text()
    text, count = re.subn(
        r'(?m)(^\[workspace\.package\][^\[]*?^version = )"[^"]+"',
        rf'\g<1>"{version}"',
        text,
        count=1,
    )
    if count != 1:
        raise SystemExit("failed to rewrite [workspace.package] version in Cargo.toml")
    CARGO_TOML.write_text(text)


def set_cargo_lock(version: str) -> None:
    text = CARGO_LOCK.read_text()
    for crate in workspace_members():
        text, count = re.subn(
            rf'(\[\[package\]\]\nname = "{re.escape(crate)}"\nversion = )"[^"]+"',
            rf'\g<1>"{version}"',
            text,
            count=1,
        )
        if count != 1:
            raise SystemExit(f"failed to rewrite {crate} version in Cargo.lock")
    CARGO_LOCK.write_text(text)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("version", nargs="?", help="X.Y.Z or X.Y.Z-dev.N to stamp into the three files")
    mode.add_argument("--next", choices=("major", "minor", "patch"), help="print the next version after --from")
    mode.add_argument("--dev", action="store_true", help="print the development version for HEAD")
    parser.add_argument("--from", dest="base", metavar="X.Y.Z", help="the version --next counts from")
    args = parser.parse_args()
    if args.next:
        if args.base is None:
            parser.error("--next needs --from")
        print(next_version(args.base, args.next))
        return
    if args.base is not None:
        parser.error("--from goes with --next")
    if args.dev:
        print(dev_version())
        return
    if not (SEMVER.fullmatch(args.version) or DEV.fullmatch(args.version)):
        parser.error(f"expected X.Y.Z or X.Y.Z-dev.N, got {args.version!r}")
    set_pyproject(args.version)
    set_cargo_toml(args.version)
    set_cargo_lock(args.version)
    print(args.version)


if __name__ == "__main__":
    main()
