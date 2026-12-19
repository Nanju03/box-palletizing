#!/usr/bin/env bash
# Rehearsal by default. Real operator panels require --assisted or --test.
set -eu
cd -- "$(dirname -- "$0")"
export OPENBLAS_NUM_THREADS=1
exec /usr/bin/python3 -I -B -u showcase/launch.py "$@"
