#!/usr/bin/env bash
# OpenArm right-arm single-joint diagnostic. Bringup is operated separately.
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
source diagnostics/field_env.bash
exec python3 -B -m diagnostics.joint_test "$@"
