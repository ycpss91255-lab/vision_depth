#!/bin/sh
# Lint: no parameter default written in code (ros_node-rs#2).
# Parameter defaults live only in config/<node>.param.yaml.
#
# Usage: sh script/lint/param_no_default.sh <dir>...
#   Scans *.rs files under each <dir>.
#   Violation: prints "<file>:<line>: <reason>" per offending line, exit 1.
#   Clean: exit 0. Nonexistent path, no argument, or find/awk error: exit 2.
#
# A violation is a call to a rclrs 0.8 ParameterBuilder method that writes a
# default value: .default( / .default_from_iter( / .default_string_array(
# (see test/sh/param_default_lint_test.sh for the API source). Comments
# (//, nested /* */) and string/char literals (incl. b"", r"", r#""#, br#""#)
# are blanked before matching.
#
# Known limits:
#   - Purely textual: any `.default(` method call counts, even on a type that
#     is not a ParameterBuilder.
#   - The `.` and the method name must be on the same line.
#   - Byte-oriented: a non-ASCII char literal such as '中' is treated as a
#     lifetime; this only matters if it hides or fakes a match.
#   - Only method-call syntax: ParameterBuilder::default(b, v) is not caught.
#   - .discriminate(...) closures are not checked (open question).

if [ "$#" -eq 0 ]; then
	echo "usage: $0 <dir>..." >&2
	exit 2
fi

for p in "$@"; do
	if [ ! -e "$p" ]; then
		echo "$0: no such path: $p" >&2
		exit 2
	fi
done

# Blank comments and literals, then report matching lines.
# State carried across lines: block-comment depth, open string (normal / raw).
# shellcheck disable=SC2016 # awk program, not shell: $0 etc. are awk's
AWK='
function reset() { depth = 0; instr = 0; raw = -1 }
FNR == 1 { reset() }
{
	line = $0; n = length(line); code = ""; i = 1
	while (i <= n) {
		c = substr(line, i, 1); c2 = substr(line, i, 2)
		if (depth > 0) {
			if (c2 == "/*") { depth++; i += 2; continue }
			if (c2 == "*/") { depth--; i += 2; code = code " "; continue }
			i++; continue
		}
		if (instr) {
			if (raw < 0) {
				if (c == "\\") { i += 2; continue }
				if (c == "\"") { instr = 0; code = code "\"\"" }
				i++; continue
			}
			if (c == "\"" && substr(line, i + 1, raw) == hashes) {
				instr = 0; code = code "\"\""; i += 1 + raw; continue
			}
			i++; continue
		}
		if (c2 == "//") break
		if (c2 == "/*") { depth = 1; i += 2; continue }
		if (c == "\"") { instr = 1; raw = -1; i++; continue }
		# raw string: r"..", r#".."#, br#".."#, cr#".."# (r not inside an identifier)
		# guard i > 1 / i > 2: busybox substr(s, 0, 1) returns the 1st char, not ""
		p1 = i > 1 ? substr(line, i - 1, 1) : ""; p2 = i > 2 ? substr(line, i - 2, 1) : ""
		if (c == "r" && (p1 !~ /[A-Za-z0-9_]/ || ((p1 == "b" || p1 == "c") && p2 !~ /[A-Za-z0-9_]/))) {
			j = i + 1; h = ""
			while (substr(line, j, 1) == "#") { h = h "#"; j++ }
			if (substr(line, j, 1) == "\"") {
				instr = 1; raw = length(h); hashes = h; i = j + 1; continue
			}
		}
		# char literal vs lifetime
		if (c == "\047") {
			if (substr(line, i + 1, 1) == "\\") {
				j = i + 3	# skip the escaped char too: an escaped quote must not end the literal
				while (j <= n && substr(line, j, 1) != "\047") j++
				code = code "\047\047"; i = j + 1; continue
			}
			if (substr(line, i + 2, 1) == "\047") { code = code "\047\047"; i += 3; continue }
		}
		code = code c; i++
	}
	if (match(code, /\.[ \t]*default(_from_iter|_string_array)?[ \t]*\(/)) {
		m = substr(code, RSTART, RLENGTH); sub(/^\.[ \t]*/, "", m); sub(/[ \t]*\($/, "", m)
		print FILENAME ":" FNR ": parameter default in code (." m "); put it in config/<node>.param.yaml"
	}
}
'

out=$(for p in "$@"; do
	find "$p" -type f -name '*.rs' -exec awk "$AWK" {} + || exit
done)
st=$?
# Fail closed: a find/awk error must not look like a clean scan.
if [ "$st" -ne 0 ]; then
	[ -n "$out" ] && printf '%s\n' "$out"
	echo "$0: scan failed (find/awk exit $st)" >&2
	exit 2
fi

if [ -n "$out" ]; then
	printf '%s\n' "$out"
	exit 1
fi
exit 0
