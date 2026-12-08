#!/usr/bin/env bash
# Checks that the CI workflow defines the required `gate` check:
#   - .github/workflows/gate.yml exists
#   - `on:` has pull_request, merge_group and push (push.branches includes main)
#   - `jobs:` has a job whose key is `gate`, with a step that runs `just test`
# Plain bash + grep/awk/sed (no YAML library). Comments are stripped and every
# check is scoped to its own block, so a comment or another job cannot satisfy it.
# Usage: tests/ci/gate_workflow_test.sh [path/to/gate.yml]   (run from repo root)
set -u

WF="${1:-.github/workflows/gate.yml}"
fails=0

pass() { printf 'PASS  %s\n' "$1"; }
fail() { printf 'FAIL  %s\n' "$1"; fails=$((fails + 1)); }
check() { # check <description> <command...>
    local desc="$1"
    shift
    if "$@"; then pass "$desc"; else fail "$desc"; fi
}

# Strip comments (whole-line and ` # ...` trailing), CRs, doc markers and blank lines.
strip_yaml() {
    sed -e 's/\r$//' -e 's/^[[:space:]]*#.*$//' -e 's/[[:space:]]#.*$//' \
        -e '/^---[[:space:]]*$/d' -e '/^[[:space:]]*$/d'
}

# block <key>: stdin is a YAML fragment whose first line sets the level of its
# direct children; prints the body of <key> at that level (deeper-indented lines,
# plus `- item` lines at the same level), preceded by an inline value if any
# (e.g. `branches: [main]` prints `  [main]`).
block() {
    awk -v key="$1" '
        function ind(s) { match(s, /^ */); return RLENGTH }
        function keyname(s,  k) {
            k = s; sub(/^ */, "", k)
            if (k !~ /:([ ]|$)/) return ""
            sub(/:([ ].*)?$/, "", k); gsub(/["\047]/, "", k)
            return k
        }
        NR == 1 { base = ind($0) }
        {
            i = ind($0)
            line = $0; sub(/^ */, "", line)
            if (inb) {
                if (i > base || (i == base && line ~ /^- /)) { print; next }
                inb = 0
            }
            if (i == base && keyname($0) == key) {
                inb = 1
                rest = $0; sub(/^[^:]*:[ ]*/, "", rest)
                if (rest != "") print "  " rest
            }
        }'
}

# has_key <key>: true if <key> is a direct child key of the fragment on stdin.
has_key() {
    awk -v key="$1" '
        function ind(s) { match(s, /^ */); return RLENGTH }
        NR == 1 { base = ind($0) }
        ind($0) == base {
            k = $0; sub(/^ */, "", k)
            if (k !~ /:([ ]|$)/) next
            sub(/:([ ].*)?$/, "", k); gsub(/["\047]/, "", k)
            if (k == key) { found = 1; exit }
        }
        END { exit !found }'
}

# list_has <value>: true if the YAML list on stdin (block `- x` or flow `[x, y]`)
# contains exactly <value>.
list_has() {
    tr '[],' '\n\n\n' | sed -e 's/^[[:space:]]*//' -e 's/^- *//' \
        -e 's/[[:space:]]*$//' -e "s/^[\"']//" -e "s/[\"']\$//" | grep -qx -- "$1"
}

# runs_just_test: true if some line of the fragment on stdin runs `just test`
# (not `just test-ci` or `just testx`).
runs_just_test() {
    grep -Eq '(^|[^[:alnum:]_-])just[[:space:]]+test([[:space:];&|"'\'']|$)'
}

if [ ! -f "$WF" ]; then
    fail "$WF exists"
    printf '\n1 check(s) failed (remaining checks need the file)\n'
    exit 1
fi
pass "$WF exists"

doc="$(strip_yaml < "$WF")"
on_blk="$(printf '%s\n' "$doc" | block on)"
jobs_blk="$(printf '%s\n' "$doc" | block jobs)"
push_blk="$(printf '%s\n' "$on_blk" | block push)"
branches_blk="$(printf '%s\n' "$push_blk" | block branches)"
gate_blk="$(printf '%s\n' "$jobs_blk" | block gate)"
steps_blk="$(printf '%s\n' "$gate_blk" | block steps)"

check "on: has pull_request" has_key pull_request <<< "$on_blk"
check "on: has merge_group" has_key merge_group <<< "$on_blk"
check "on: has push" has_key push <<< "$on_blk"
check "on.push.branches includes main" list_has main <<< "$branches_blk"
check "jobs: has job key 'gate'" has_key gate <<< "$jobs_blk"
check "jobs.gate.steps has a step running 'just test'" runs_just_test <<< "$steps_blk"

if [ "$fails" -gt 0 ]; then
    printf '\n%d check(s) failed\n' "$fails"
    exit 1
fi
printf '\nall checks passed\n'
