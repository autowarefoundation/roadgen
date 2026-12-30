#!/usr/bin/env bash
# Build roadgen's wheel for Pyodide: `roadgen-*-cp39-abi3-pyemscripten_<abi>_wasm32.whl`,
# the one PyPI carries for a browser to install.
#
#   tools/pyodide/build.sh [OUT_DIR]      # default: dist
#
# Not the demo page's wheel, which .github/workflows/pages.yml builds for the older
# Pyodide the page ships.
#
# Needs `uv` and `rustup`. Everything else is fetched into $WORK when it is missing:
# pyodide-build, Pyodide's cross-build environment with its Emscripten, and the Rust
# toolchain that environment names.
#
#   PYODIDE_VERSION   the Pyodide to build for (default: the one package.json pins,
#                     which is the one smoke.mjs loads the wheel in)
#   WORK              where the tools and cargo's target directory go
#                     (default: target/pyodide)
set -euo pipefail

here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
root=$(cd "${here}/../.." && pwd)
out=${1:-${root}/dist}
mkdir -p "${out}"
out=$(cd "${out}" && pwd)

PYODIDE_BUILD=0.39.4
PYODIDE_VERSION=${PYODIDE_VERSION:-$(sed -n 's/.*"pyodide": "\([0-9.]*\)".*/\1/p' "${here}/package.json")}
WORK=${WORK:-${root}/target/pyodide}
mkdir -p "${WORK}"
WORK=$(cd "${WORK}" && pwd)
export PYODIDE_XBUILDENV_PATH=${WORK}/xbuildenv-${PYODIDE_VERSION}

pyodide=${WORK}/venv-${PYODIDE_BUILD}/bin/pyodide
# Asked to run rather than looked for: the Python uv fetched for it is outside $WORK, so
# a $WORK brought back from a cache can hold a `pyodide` with no interpreter.
if ! "${pyodide}" --version >/dev/null 2>&1; then
  uv venv --quiet --clear --python 3.14 "${WORK}/venv-${PYODIDE_BUILD}"
  uv pip install --quiet --python "${WORK}/venv-${PYODIDE_BUILD}" "pyodide-build==${PYODIDE_BUILD}"
fi

# By URL rather than by version, which would be looked up through a metadata service:
# the pin is the point. The marker is written last, so that an interrupted install is
# made again rather than used.
if [ ! -f "${PYODIDE_XBUILDENV_PATH}/.complete" ]; then
  "${pyodide}" xbuildenv install --url \
    "https://github.com/pyodide/pyodide/releases/download/${PYODIDE_VERSION}/xbuildenv-${PYODIDE_VERSION}.tar.bz2"
  "${pyodide}" xbuildenv install-emscripten
  touch "${PYODIDE_XBUILDENV_PATH}/.complete"
fi
# shellcheck disable=SC1091
source "$("${pyodide}" config get emsdk_dir)/emsdk_env.sh" >/dev/null 2>&1

# The Rust that Pyodide itself is built with: the target's exception ABI has to be the
# interpreter's.
RUSTUP_TOOLCHAIN=$("${pyodide}" config get rust_toolchain)
export RUSTUP_TOOLCHAIN
rustup toolchain install "${RUSTUP_TOOLCHAIN}" --profile minimal \
  --target wasm32-unknown-emscripten

# abi3, as the Linux wheels are, so that the wheel is not tied to one Python version.
export CARGO_TARGET_DIR=${WORK}/target
cd "${root}"
"${pyodide}" build -o "${out}" -C build-args="--locked --features pyo3/abi3-py39"
ls -l "${out}"/roadgen-*-pyemscripten_*_wasm32.whl
