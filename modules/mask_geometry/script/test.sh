#!/usr/bin/env bash
set -uo pipefail
rc=0
cargo test --workspace --no-fail-fast || rc=1
bash script/check_scope.sh || rc=1
bats test/bats || rc=1
exit "${rc}"
