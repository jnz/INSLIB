#!/usr/bin/env bash
# (c) Jan Zwiener (jan@zwiener.org)
#
# Vendor the clang-tidy and cppcheck versions of the public CI into
# .tools/, without touching any system package database. Companion of
# scripts/fetch_ci_clang_format.sh.
#
# Why: .github/workflows/ci.yml runs `make check-all` on ubuntu-22.04,
# whose packages are clang-tidy 14 and cppcheck 2.7. Newer releases add
# checks and report findings the CI never sees, so `make check-all` (and
# with it `make release-check` and scripts/release_public.sh) fails on a
# newer distribution although the public CI would pass, and the reverse
# hides nothing either. With these copies in .tools/ the Makefile uses
# them instead of whatever is on PATH, so the local verdict matches CI.
# The CI itself does not run this script, it takes both from apt.
#
# Usage:
#   scripts/fetch_ci_static_analysis.sh
#
# clang-tidy: the `clang-tidy` wheel from PyPI (official LLVM binaries).
# 14.0.6 is the closest wheel to Ubuntu 22.04's 14.0.0. The wheel has no
# compiler builtin headers (stddef.h, stdbool.h), the Makefile passes the
# host gcc's ones.
# cppcheck: built from the 2.7 source release (a C++ compiler and make are
# needed, a few minutes). The tarball is checked against its SHA-256.
set -euo pipefail
cd "$(dirname "$0")/.." # repo root

CLANG_TIDY_VERSION="14.0.6"
CPPCHECK_VERSION="2.7"
CPPCHECK_SHA256="5fd20549bb2fabf9a8026f772779d8cc6a5782c8f17500408529f7747afbc526"
PYTHON="${PYTHON:-python3}"

TIDY_DEST=".tools/clang-tidy"
TIDY_BIN="$TIDY_DEST/clang_tidy/data/bin/clang-tidy"
CPPCHECK_DEST=".tools/cppcheck"
CPPCHECK_BIN="$CPPCHECK_DEST/cppcheck"

if [ -x "$TIDY_BIN" ] && "$TIDY_BIN" --version | grep -q "version $CLANG_TIDY_VERSION\$"; then
    echo "already installed: clang-tidy $CLANG_TIDY_VERSION"
else
    rm -rf "$TIDY_DEST"
    "$PYTHON" -m pip install --quiet --disable-pip-version-check --no-deps \
        --target "$TIDY_DEST" "clang-tidy==$CLANG_TIDY_VERSION"
    echo "installed: clang-tidy $("$TIDY_BIN" --version | sed -n 's/.*version //p')"
fi

if [ -x "$CPPCHECK_BIN" ] && "$CPPCHECK_BIN" --version | grep -q "^Cppcheck $CPPCHECK_VERSION\$"; then
    echo "already installed: cppcheck $CPPCHECK_VERSION"
else
    work="$(mktemp -d)"
    trap 'rm -rf "$work"' EXIT
    curl -sSfL -o "$work/cppcheck.tar.gz" \
        "https://github.com/danmar/cppcheck/archive/refs/tags/$CPPCHECK_VERSION.tar.gz"
    echo "$CPPCHECK_SHA256  $work/cppcheck.tar.gz" | sha256sum -c --quiet -
    tar -xzf "$work/cppcheck.tar.gz" -C "$work"
    # MATCHCOMPILER=no: skip the Python code generation step. The forced
    # includes let a current g++ build this 2022 source, which still relies
    # on <cstdint>/<limits> arriving through other headers.
    make -C "$work/cppcheck-$CPPCHECK_VERSION" -j"$(nproc 2>/dev/null || echo 4)" \
        MATCHCOMPILER=no CXXFLAGS="-O2 -w -include cstdint -include limits" cppcheck \
        > "$work/build.log" 2>&1 || { tail -20 "$work/build.log" >&2; exit 1; }
    # cppcheck looks for its library configurations in cfg/ next to the binary.
    rm -rf "$CPPCHECK_DEST"
    mkdir -p "$CPPCHECK_DEST"
    cp "$work/cppcheck-$CPPCHECK_VERSION/cppcheck" "$CPPCHECK_DEST/"
    cp -r "$work/cppcheck-$CPPCHECK_VERSION/cfg" "$CPPCHECK_DEST/"
    echo "installed: $("$CPPCHECK_BIN" --version)"
fi
