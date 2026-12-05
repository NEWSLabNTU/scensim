#!/bin/bash
# `just setup-test-deps` (#154): the Python packages the live tests need and the host's Python
# may lack, into SCENSIM_TEST_PYDEPS (a host setting, in .env) by pip --target: nothing
# system-wide, nothing in ~/.local. Today pyzmq, pinned. The gate refuses to start without it.
# SETUP_TEST_DEPS_PIP replaces `python3 -m pip` (scripts/test_setup_test_deps.py's stub).
set -euo pipefail
PYZMQ=27.3.0
dir=${SCENSIM_TEST_PYDEPS:-}
if [ -z "$dir" ]; then
    echo "setup-test-deps: SCENSIM_TEST_PYDEPS is unset: name a directory for the test" \
         "dependencies in .env (a host setting), e.g. SCENSIM_TEST_PYDEPS=/var/tmp/\$USER/pydeps" >&2
    exit 2
fi
if [ -n "${SETUP_TEST_DEPS_PIP:-}" ]; then pip=("$SETUP_TEST_DEPS_PIP"); else pip=(python3 -m pip); fi
mkdir -p "$dir"
"${pip[@]}" install --target "$dir" --upgrade --no-deps "pyzmq==$PYZMQ"
echo "setup-test-deps: pyzmq $PYZMQ in $dir"
