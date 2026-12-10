#!/bin/sh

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
		p1 = i > 1 ? substr(line, i - 1, 1) : ""; p2 = i > 2 ? substr(line, i - 2, 1) : ""
		if (c == "r" && (p1 !~ /[A-Za-z0-9_]/ || ((p1 == "b" || p1 == "c") && p2 !~ /[A-Za-z0-9_]/))) {
			j = i + 1; h = ""
			while (substr(line, j, 1) == "#") { h = h "#"; j++ }
			if (substr(line, j, 1) == "\"") {
				instr = 1; raw = length(h); hashes = h; i = j + 1; continue
			}
		}
		if (c == "\047") {
			if (substr(line, i + 1, 1) == "\\") {
				j = i + 3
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
