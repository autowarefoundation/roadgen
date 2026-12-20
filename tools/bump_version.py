#!/usr/bin/env python3
"""Sets the release version in every place that has to agree on it.

The version lives in three files: `pyproject.toml` (what PyPI sees), `Cargo.toml`'s
`[workspace.package]` (what every crate carries, and what `roadgen.__version__`
reports), and `Cargo.lock` (one entry per workspace crate, which `cargo --locked`
would otherwise reject). Editing them by hand is how they drift, so the release
workflow calls this instead.

A release is a tag, not a commit: the release workflow works out the next version
from the last `v*` tag, pushes the tag, and stamps that version into the three files
of the checkout it builds from, without committing them. So the files on main keep
whatever version they were last committed with.

    tools/bump_version.py 0.4.2                      # set exactly (the build jobs)
    tools/bump_version.py patch                      # 0.1.0 -> 0.1.1, in the files
    tools/bump_version.py minor                      # 0.1.0 -> 0.2.0
    tools/bump_version.py major                      # 0.1.0 -> 1.0.0
    tools/bump_version.py --next minor --from 0.4.2  # print 0.5.0, write nothing

The single line printed to stdout is the new version. Nothing else is printed there,
so it can be captured directly. With `--next` nothing is written; without `--from`
the base is the version in pyproject.toml.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PYPROJECT = ROOT / "pyproject.toml"
CARGO_TOML = ROOT / "Cargo.toml"
CARGO_LOCK = ROOT / "Cargo.lock"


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


def current_version() -> str:
    text = PYPROJECT.read_text()
    match = re.search(r'(?m)^\[project\][^\[]*?^version = "([^"]+)"', text)
    if match is None:
        raise SystemExit("could not find [project] version in pyproject.toml")
    return match.group(1)


def next_version(current: str, spec: str) -> str:
    if spec not in {"major", "minor", "patch"}:
        if not re.fullmatch(r"\d+\.\d+\.\d+", spec):
            raise SystemExit(f"expected major|minor|patch or an X.Y.Z version, got {spec!r}")
        return spec
    major, minor, patch = (int(part) for part in current.split("."))
    if spec == "major":
        return f"{major + 1}.0.0"
    if spec == "minor":
        return f"{major}.{minor + 1}.0"
    return f"{major}.{minor}.{patch + 1}"


def set_pyproject(version: str) -> None:
    text = PYPROJECT.read_text()
    text, count = re.subn(
        r'(?m)(^\[project\][^\[]*?^version = )"[^"]+"',
        rf'\g<1>"{version}"',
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
    args = sys.argv[1:]
    if args[:1] == ["--next"]:
        if len(args) == 2:
            base = current_version()
        elif len(args) == 4 and args[2] == "--from":
            base = args[3]
            if not re.fullmatch(r"\d+\.\d+\.\d+", base):
                raise SystemExit(f"expected an X.Y.Z version after --from, got {base!r}")
        else:
            raise SystemExit(__doc__)
        if args[1] not in {"major", "minor", "patch"}:
            raise SystemExit(f"expected major|minor|patch after --next, got {args[1]!r}")
        print(next_version(base, args[1]))
        return
    if len(args) != 1:
        raise SystemExit(__doc__)
    version = next_version(current_version(), args[0])
    set_pyproject(version)
    set_cargo_toml(version)
    set_cargo_lock(version)
    print(version)


if __name__ == "__main__":
    main()
