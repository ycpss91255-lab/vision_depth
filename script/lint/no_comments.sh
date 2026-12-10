#!/bin/sh
set -u

AWK_RS='
function report(text) {
	if (text ~ /^(\/\/|\/\*)[ \t]*SPDX-License-Identifier:/) return
	print FILENAME ":" FNR ": " text
	found = 1
}
FNR == 1 { depth = 0; instr = 0; raw = -1 }
{
	line = $0; n = length(line); i = 1; hit = ""
	if (depth > 0) hit = line
	while (i <= n) {
		c = substr(line, i, 1); c2 = substr(line, i, 2)
		if (depth > 0) {
			if (c2 == "/*") { depth++; i += 2; continue }
			if (c2 == "*/") { depth--; i += 2; continue }
			i++; continue
		}
		if (instr) {
			if (raw < 0) {
				if (c == "\\") { i += 2; continue }
				if (c == "\"") instr = 0
				i++; continue
			}
			if (c == "\"" && substr(line, i + 1, raw) == hashes) { instr = 0; i += 1 + raw; continue }
			i++; continue
		}
		if (c2 == "//") { if (hit == "") hit = substr(line, i); break }
		if (c2 == "/*") { if (hit == "") hit = substr(line, i); depth = 1; i += 2; continue }
		if (c == "\"") { instr = 1; raw = -1; i++; continue }
		p1 = i > 1 ? substr(line, i - 1, 1) : ""; p2 = i > 2 ? substr(line, i - 2, 1) : ""
		if (c == "r" && (p1 !~ /[A-Za-z0-9_]/ || ((p1 == "b" || p1 == "c") && p2 !~ /[A-Za-z0-9_]/))) {
			j = i + 1; h = ""
			while (substr(line, j, 1) == "#") { h = h "#"; j++ }
			if (substr(line, j, 1) == "\"") { instr = 1; raw = length(h); hashes = h; i = j + 1; continue }
		}
		if (c == "\047") {
			if (substr(line, i + 1, 1) == "\\") {
				j = i + 3
				while (j <= n && substr(line, j, 1) != "\047") j++
				i = j + 1; continue
			}
			if (substr(line, i + 2, 1) == "\047") { i += 3; continue }
		}
		i++
	}
	if (hit != "") report(hit)
}
END { exit found }
'

AWK_HASH='
function report(text) {
	if (text ~ /^#[ \t]*SPDX-License-Identifier:/) return
	if (mode == "sh" && text ~ /^#[ \t]*bats[ \t]+(test_tags|file_tags)=/) return
	print FILENAME ":" FNR ": " text
	found = 1
}
function shlike() { return mode == "sh" || mode == "just" || mode == "docker" }
FNR == 1 { q = ""; hd = ""; lead = 1; first = 0 }
{
	line = $0
	if (hd != "") {
		t = line; if (mode == "just") sub(/^[ \t]+/, "", t); else sub(/^\t+/, "", t)
		if (t == hd) hd = ""
		next
	}
	if (FNR == 1 && line ~ /^#!/) { lead = 2; next }
	if (mode == "just" && q == "" && line ~ /[^ \t]/) {
		if (line ~ /^[^ \t]/) first = 1
		else if (first) { first = 0; if (line ~ /^[ \t]+#!/) next }
	}
	if (mode == "docker" && FNR == lead && line ~ /^#[ \t]*(syntax|escape|check)=/) { lead++; next }
	n = length(line); i = 1; pend = ""; ar = 0
	while (i <= n) {
		c = substr(line, i, 1)
		if (q != "") {
			if (length(q) == 3) {
				if (substr(line, i, 3) == q) { q = ""; i += 3; continue }
				if (c == "\\" && q == "\"\"\"") { i += 2; continue }
				i++; continue
			}
			if (c == "\\" && (q == "\"" || mode == "py")) { i += 2; continue }
			if (c == q) q = ""
			i++; continue
		}
		p = i > 1 ? substr(line, i - 1, 1) : ""
		if (c == "\\" && shlike()) { i += 2; continue }
		if (c == "#") {
			if (mode == "py" || mode == "toml" || p == "" || p ~ /[ \t]/ || (shlike() && p == ";")) {
				report(substr(line, i)); break
			}
			i++; continue
		}
		if ((mode == "py" || mode == "toml") && (substr(line, i, 3) == "\"\"\"" || substr(line, i, 3) == "\047\047\047")) {
			q = substr(line, i, 3); i += 3; continue
		}
		if (c == "\"" || c == "\047") {
			if (mode != "yaml" || p == "" || p ~ /[ \t:,\[\{-]/) { q = c; i++; continue }
		}
		if (shlike() && substr(line, i, 2) == "((") { ar++; i += 2; continue }
		if (shlike() && ar > 0 && substr(line, i, 2) == "))") { ar--; i += 2; continue }
		if (shlike() && ar == 0 && pend == "" && substr(line, i, 2) == "<<" && substr(line, i + 2, 1) != "<") {
			rest = substr(line, i + 2); sub(/^-/, "", rest); sub(/^[ \t]*/, "", rest)
			if (match(rest, /^["\047]?[A-Za-z_][A-Za-z0-9_]*/)) {
				pend = substr(rest, RSTART, RLENGTH); sub(/^["\047]/, "", pend)
			}
			i += 2; continue
		}
		i++
	}
	if (mode == "yaml" || (length(q) == 1 && (mode == "py" || mode == "toml"))) q = ""
	if (pend != "") hd = pend
}
END { exit found }
'

AWK_XML='
function report(text) {
	if (text ~ /^<!--[ \t]*SPDX-License-Identifier:/) return
	print FILENAME ":" FNR ": " text
	found = 1
}
FNR == 1 { cm = 0; cd = 0; tag = 0; q = "" }
{
	line = $0; n = length(line); i = 1; hit = ""
	if (cm) hit = line
	while (i <= n) {
		c = substr(line, i, 1)
		if (cm) {
			if (substr(line, i, 3) == "-->") { cm = 0; i += 3; continue }
			i++; continue
		}
		if (cd) {
			if (substr(line, i, 3) == "]]>") { cd = 0; i += 3; continue }
			i++; continue
		}
		if (q != "") { if (c == q) q = ""; i++; continue }
		if (tag) {
			if (c == "\"" || c == "\047") q = c
			else if (c == ">") tag = 0
			i++; continue
		}
		if (substr(line, i, 4) == "<!--") { if (hit == "") hit = substr(line, i); cm = 1; i += 4; continue }
		if (substr(line, i, 9) == "<![CDATA[") { cd = 1; i += 9; continue }
		if (c == "<") tag = 1
		i++
	}
	if (hit != "") report(hit)
}
END { exit found }
'

lang_of() {
	case "$1" in
	.base/* | ./.base/*) echo skip ;;
	*.rs) echo rs ;;
	*.sh | *.bash | *.bats) echo sh ;;
	*.yaml | *.yml) echo yaml ;;
	*.toml) echo toml ;;
	*.py) echo py ;;
	*.xml) echo xml ;;
	justfile | */justfile | Justfile | */Justfile | *.just) echo just ;;
	Dockerfile | */Dockerfile | *.Dockerfile | */Dockerfile.* | Dockerfile.*) echo docker ;;
	*) echo skip ;;
	esac
}

files() {
	if [ "$#" -gt 0 ]; then
		printf '%s\n' "$@"
	else
		cat
	fi
}

files "$@" | {
	rc=0
	seen=0
	while IFS= read -r f; do
		[ -n "$f" ] || continue
		seen=1
		lang=$(lang_of "$f")
		[ "$lang" = skip ] && continue
		if [ ! -f "$f" ]; then
			echo "$0: no such file: $f" >&2
			rc=2
			continue
		fi
		if [ "$lang" = rs ]; then
			awk "$AWK_RS" "$f"
		elif [ "$lang" = xml ]; then
			awk "$AWK_XML" "$f"
		else
			awk -v mode="$lang" "$AWK_HASH" "$f"
		fi
		st=$?
		if [ "$st" -eq 1 ]; then
			[ "$rc" -eq 0 ] && rc=1
		elif [ "$st" -ne 0 ]; then
			echo "$0: scan failed: $f" >&2
			rc=2
		fi
	done
	if [ "$seen" -eq 0 ]; then
		echo "$0: empty file list" >&2
		exit 2
	fi
	exit "$rc"
}
