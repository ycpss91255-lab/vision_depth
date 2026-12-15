#!/usr/bin/env bats

setup() {
  load test_helper
  cd "${MG_SRC}"
}

@test "example contains small input and expected JSON files" {
  python3 - <<'PY'
import json
from pathlib import Path

root = Path("example")
for name in ("input.json", "expected.json"):
    path = root / name
    assert path.is_file(), path
    assert 0 < path.stat().st_size <= 64 * 1024, path
    json.loads(path.read_text())
PY
}

run_example() {
  run timeout --kill-after=5 300 script/e2e.sh "$@"
  echo "${output}"
}

@test "e2e accepts the checked-in example" {
  run_example
  [ "${status}" -eq 0 ]
  [ "${lines[-1]}" = "E2E PASS" ]
  [ "$(grep -c ' PASS$' <<<"${output}")" -eq 14 ]
  grep -qE '^geometries\[0\]\.centroid\.y +\| +0\.005000 +\| +0\.005000 +\| +0\.000001 +\| +PASS$' <<<"${output}"
  grep -qE '^geometries\[0\]\.coef\.a +\| +0\.000000 +\| +0\.000000 ' <<<"${output}"
  [ "$(grep -cE '^\[|^Starting >>>' <<<"${output}")" -eq 0 ]
}

@test "e2e rejects a wrong point count in a temporary copy" {
  local copy="${BATS_TEST_TMPDIR}/example"
  cp -R example "${copy}"
  python3 - "${copy}/expected.json" <<'PY'
import json
from pathlib import Path
import sys

path = Path(sys.argv[1])
expected = json.loads(path.read_text())
expected["geometries"][0]["n_points"] += 1
path.write_text(json.dumps(expected))
PY
  run_example "${copy}"
  [ "${status}" -ne 0 ]
  [ "${lines[-1]}" = "E2E FAIL" ]
  grep -E 'n_points.*FAIL|FAIL.*n_points' <<<"${output}"
  grep -F "[mask_geometry]: request 'example'" <<<"${output}"
}

@test "e2e reports FAIL, never PASS, when it is terminated part way" {
  local bin="${BATS_TEST_TMPDIR}/bin"
  mkdir -p "${bin}"
  printf '#!/bin/sh\nkill -TERM "$PPID"\n' >"${bin}/timeout"
  chmod +x "${bin}/timeout"
  run env "PATH=${bin}:${PATH}" script/e2e.sh
  echo "exit=${status} ${output}"
  [ "${status}" -ne 0 ]
  [ "${lines[-1]}" = "E2E FAIL" ]
}
