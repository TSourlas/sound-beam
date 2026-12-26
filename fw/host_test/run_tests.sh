#!/bin/sh
# Build and run all host tests.
#
#   sh fw/host_test/run_tests.sh           tests the committed reference vectors and coefficients;
#                                          rewrites nothing
#   sh fw/host_test/run_tests.sh --regen   the same first; then regenerates fw/host_test/vectors/ and
#                                          fw/common/dsp/beam_dsp_coeffs.h from the Python model in
#                                          sim/ (needs sim/.venv), lists what changed and tests again
#
# Regenerating rewrites both the expected values (vectors) and code under test (the coefficient
# header, which is also compiled into the RP2350 image). It used to happen on every run, before the
# tests, so a run never tested what was committed. Now a regeneration is asked for, comes after a
# run on the committed files, and its changes are listed (and fail the run if the tests then fail).
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
REGEN=0
[ "$1" = "--regen" ] && REGEN=1

build_and_test() {
  cmake -S "$HERE" -B "$ROOT/build/host_test" -G Ninja -DCMAKE_BUILD_TYPE=Release >/dev/null
  cmake --build "$ROOT/build/host_test"
  ctest --test-dir "$ROOT/build/host_test" --output-on-failure
}

echo "== host tests on the committed vectors and coefficients"
build_and_test

if [ "$REGEN" = 1 ]; then
  if [ ! -x "$ROOT/sim/.venv/bin/python" ]; then
    echo "--regen needs sim/.venv (see sim/README.md)" >&2
    exit 2
  fi
  echo "== regenerating vectors and coefficients from sim/"
  (cd "$ROOT/sim" && [ -f out/preemph_params.npy ] || .venv/bin/python run_all.py --quick)
  (cd "$ROOT/sim" && .venv/bin/python gen_vectors.py)
  if git -C "$ROOT" diff --quiet -- fw/host_test/vectors fw/common/dsp/beam_dsp_coeffs.h; then
    echo "== regeneration changed nothing"
  else
    echo "== regeneration CHANGED these files (review and commit them, or git checkout them):"
    git -C "$ROOT" diff --stat -- fw/host_test/vectors fw/common/dsp/beam_dsp_coeffs.h
  fi
  echo "== host tests on the regenerated files"
  build_and_test
fi
