#!/usr/bin/env bash
# `just test` inside the module test image (via script/in_env.sh): the
# cargo tests of the workspace, then the bats specs in test/bats/. Both
# always run; the exit status is non-zero if either failed.
set -uo pipefail
rc=0
cargo test --workspace --no-fail-fast || rc=1
bats test/bats || rc=1
exit "${rc}"
