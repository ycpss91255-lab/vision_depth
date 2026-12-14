#!/usr/bin/env bats

setup() {
  load test_helper
}

unbounded_ros2_calls() {
  cd "$1" || return 1
  find test -type f \( -name '*.bats' -o -name '*.bash' \) ! -path test/bats/06_ros2_timeout.bats | sort |
    xargs awk '
      FNR == 1 { cmd = ""; cont = 0 }
      {
        if (!cont) { cmd = ""; start = FNR }
        cmd = cmd " " $0
        if ($0 ~ /\\$/) { cont = 1; next }
        cont = 0
        c = cmd
        sub(/^[[:space:]]+/, "", c)
        if (c ~ /^(#|@test[[:space:]]|echo[[:space:]])/) next
        if (match(c, /(^|[^[:alnum:]_\/.-])ros2[[:space:]]+(node|topic|pkg|daemon|interface|run|launch|param|service|action|bag|lifecycle|component|doctor|multicast|wtf)([[:space:]]|$)/) == 0) next
        before = substr(c, 1, RSTART)
        if (before ~ /(^|[[:space:]])start_node[[:space:]]+$/) next
        if (before ~ /(^|[[:space:]'\''"(])timeout[[:space:]]/ && before ~ /--kill-after/) next
        print FILENAME ":" start ": " c
      }
    '
}

@test "every foreground ros2 call in the test sources runs under timeout --kill-after" {
  run unbounded_ros2_calls "${MG_SRC}"
  echo "exit=${status}"
  echo "unbounded ros2 calls:"
  echo "${output}"
  [ "${status}" -eq 0 ]
  [ -z "${output}" ]
}

@test "the scanner reports an unbounded ros2 call and accepts bounded and teardown-owned ones" {
  local root="${BATS_TEST_TMPDIR}/scan"
  mkdir -p "${root}/test"
  cat >"${root}/test/sample.bash" <<'SH'
a() {
  info="$(ros2 node info --no-daemon "${NODE}")" || true
  b="$(timeout --kill-after=2 10 ros2 node info "${NODE}")"
  run timeout --signal=INT --kill-after=5 60 bash -c \
    'ros2 interface show x/msg/Y'
  start_node ros2 run pkg exe
  ros2 pkg prefix --share pkg
}
SH
  run unbounded_ros2_calls "${root}"
  echo "${output}"
  [ "${status}" -eq 0 ]
  [ "$(wc -l <<<"${output}")" -eq 2 ]
  grep -q '^test/sample.bash:2: ' <<<"${output}"
  grep -q '^test/sample.bash:7: ' <<<"${output}"
}
