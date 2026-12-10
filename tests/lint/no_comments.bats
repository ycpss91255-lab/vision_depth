#!/usr/bin/env bats

setup() {
  LINT="$(cd "${BATS_TEST_DIRNAME}/../.." && pwd)/script/lint/no_comments.sh"
  FX="${BATS_TEST_TMPDIR}/repo"
  mkdir -p "${FX}"
  cd "${FX}"
}

fx() {
  mkdir -p "$(dirname "$1")"
  cat >"$1"
}

flags() {
  run sh "${LINT}" "$1"
  echo "exit=${status}"
  echo "${output}"
  [ "${status}" -eq 1 ]
  [[ "${output}" == *"$1:$2:"* ]]
}

clean() {
  run sh "${LINT}" "$@"
  echo "exit=${status}"
  echo "${output}"
  [ "${status}" -eq 0 ]
  [ -z "${output}" ]
}

@test "rust: line comment" {
  printf 'fn main() {\n    let x = 1; // note\n}\n' | fx a.rs
  flags a.rs 2
}

@test "rust: outer doc comment" {
  printf '/// doc\nfn f() {}\n' | fx a.rs
  flags a.rs 1
}

@test "rust: inner doc comment" {
  printf 'fn f() {}\n//! crate doc\n' | fx a.rs
  flags a.rs 2
}

@test "rust: block comment, every line of it" {
  printf 'fn f() {}\n/* one\n   two */\nfn g() {}\n' | fx a.rs
  flags a.rs 2
  [[ "${output}" == *"a.rs:3:"* ]]
  [[ "${output}" != *"a.rs:4:"* ]]
}

@test "rust: nested block comment" {
  printf '/* a /* b */ c\n*/\nfn f() {}\n' | fx a.rs
  flags a.rs 1
  [[ "${output}" == *"a.rs:2:"* ]]
  [[ "${output}" != *"a.rs:3:"* ]]
}

@test "rust: // and /* in strings, raw strings, chars, attributes are code" {
  fx a.rs <<'EOF'
#![allow(dead_code)]
#[derive(Debug)]
struct S;
const U: &str = "http://example.com/*x*/";
const R: &str = r#"a "// b" #c"#;
const B: &[u8] = br"//";
const Q: char = '"';
const E: char = '\'';
fn f<'a>(x: &'a str) -> &'a str { x }
const M: &str = "multi
// still string
";
EOF
  clean a.rs
}

@test "rust: SPDX line is allowed" {
  printf '// SPDX-License-Identifier: Apache-2.0\nfn f() {}\n' | fx a.rs
  clean a.rs
}

@test "shell: full-line and trailing comments" {
  printf '#!/bin/sh\n# note\necho hi # trailing\n' | fx a.sh
  flags a.sh 2
  [[ "${output}" == *"a.sh:3:"* ]]
}

@test "bash and bats files are scanned" {
  printf 'x=1\n  # indented\n' | fx a.bash
  flags a.bash 2
  printf '#!/usr/bin/env bats\n@test "t" {\n  true # c\n}\n' | fx b.bats
  flags b.bats 3
}

@test "shell: # inside strings, parameter expansion, URLs is code" {
  fx a.sh <<'EOF'
#!/usr/bin/env bash
echo "a # b" 'c # d'
echo "${#arr[@]}" "$#" "${x#pre}" "${x##*/}"
curl https://example.com/#frag
echo \# literal
n=$((16#ff))
s="multi
# still string
"
cat <<EOT
# heredoc body
EOT
cat <<-'X'
	# quoted heredoc
	X
echo done
EOF
  clean a.sh
}

@test "shell: comment after a heredoc is caught" {
  printf 'cat <<EOT\n# body\nEOT\n# after\n' | fx a.sh
  flags a.sh 4
  [[ "${output}" != *"a.sh:2:"* ]]
}

@test "shell: shebang only on line 1" {
  printf '#!/bin/sh\necho\n#!/bin/sh\n' | fx a.sh
  flags a.sh 3
  [[ "${output}" != *"a.sh:1:"* ]]
}

@test "bats: test_tags and file_tags directives are allowed" {
  printf '#!/usr/bin/env bats\n# bats file_tags=slow\n# bats test_tags=x\n@test "t" { true; }\n' | fx a.bats
  clean a.bats
}

@test "yaml: comments caught, quoted # and URL fragments are values" {
  printf "a: 1 # c\n" | fx a.yaml
  flags a.yaml 1
  fx b.yml <<'EOF'
k: '#'
v: "x # y"
u: https://example.com/#x
w: a#b
it: don't # not a string start
EOF
  flags b.yml 5
  [[ "${output}" != *"b.yml:1:"* ]]
  [[ "${output}" != *"b.yml:2:"* ]]
  [[ "${output}" != *"b.yml:3:"* ]]
  [[ "${output}" != *"b.yml:4:"* ]]
}

@test "toml: comments caught, strings kept" {
  fx a.toml <<'EOF'
a = "x # y"
b = 'p # q'
c = """
# in multiline
"""
d = 1 # c
EOF
  flags a.toml 6
  [ "$(grep -c . <<<"${output}")" -eq 1 ]
}

@test "justfile: comments caught, quoted # kept" {
  fx justfile <<'EOF'
# doc
x := "#"
r:
    echo '#' "{{x}}" # trailing
EOF
  flags justfile 1
  [[ "${output}" == *"justfile:4:"* ]]
  [[ "${output}" != *"justfile:2:"* ]]
  printf 'a:\n  # c\n' | fx sub/justfile
  flags sub/justfile 2
}

@test "justfile: indented shebang on the first recipe body line is allowed" {
  fx justfile <<'JUST'
r:
    #!/usr/bin/env bash
    echo hi

s:
    #!/bin/sh
    echo hi
JUST
  clean justfile
}

@test "justfile: indented #! after the first recipe body line is a comment" {
  fx justfile <<'JUST'
r:
    echo hi
    #!/usr/bin/env bash
JUST
  flags justfile 3
}

@test "justfile: comment after an indented heredoc is caught" {
  fx justfile <<'JUST'
r:
    cat <<EOT
    # body
    EOT
    # after
JUST
  flags justfile 5
  [[ "${output}" != *"justfile:3:"* ]]
}

@test "shell: comment after arithmetic shift is caught" {
  fx a.sh <<'SH'
echo $((a<<b))
# after
SH
  flags a.sh 2
}

@test "Dockerfile: comments caught, parser directives allowed" {
  fx Dockerfile <<'EOF'
# syntax=docker/dockerfile:1
# escape=\
FROM alpine
# stage
RUN echo "#" && echo x # trailing
EOF
  flags Dockerfile 4
  [[ "${output}" == *"Dockerfile:5:"* ]]
  [[ "${output}" != *"Dockerfile:1:"* ]]
  [[ "${output}" != *"Dockerfile:2:"* ]]
}

@test "Dockerfile: syntax directive after an instruction is a comment" {
  printf 'FROM alpine\n# syntax=docker/dockerfile:1\n' | fx sub/Dockerfile
  flags sub/Dockerfile 2
}

@test "python: comments caught, strings and docstrings kept" {
  fx a.py <<'EOF'
#!/usr/bin/env python3
"""doc # not a comment"""
s = "a # b"
t = 'c # d'
u = """
# in docstring
"""
x = 1  # trailing
EOF
  flags a.py 8
  [ "$(grep -c . <<<"${output}")" -eq 1 ]
}

@test "xml: single-line and trailing comments" {
  fx a.xml <<'EOF'
<?xml version="1.0"?>
<!-- note -->
<launch>
  <arg name="x"/> <!-- trailing -->
</launch>
EOF
  flags a.xml 2
  [[ "${output}" == *"a.xml:4:"* ]]
  [ "$(grep -c . <<<"${output}")" -eq 2 ]
}

@test "xml: multi-line comment, every line of it" {
  fx sub/b.launch.xml <<'EOF'
<launch>
  <!-- one
       two
  -->
  <node pkg="p"/>
</launch>
EOF
  flags sub/b.launch.xml 2
  [[ "${output}" == *"sub/b.launch.xml:3:"* ]]
  [[ "${output}" == *"sub/b.launch.xml:4:"* ]]
  [[ "${output}" != *"sub/b.launch.xml:5:"* ]]
}

@test "xml: <!-- in attribute values and CDATA is not a comment" {
  fx a.xml <<'EOF'
<?xml version="1.0"?>
<launch>
  <arg name="a" value="&lt;!-- x"/>
  <arg name="b" value='# // <!--'/>
  <d><![CDATA[ <!-- not a comment --> ]]></d>
  <e><![CDATA[
<!-- still CDATA
]]></e>
</launch>
EOF
  clean a.xml
}

@test "xml: SPDX comment is allowed" {
  printf '<!-- SPDX-License-Identifier: MIT -->\n<a/>\n' | fx a.xml
  clean a.xml
}

@test "SPDX lines are allowed in hash languages" {
  printf '#!/bin/sh\n# SPDX-License-Identifier: MIT\necho\n' | fx a.sh
  printf '# SPDX-License-Identifier: MIT\nk: 1\n' | fx a.yaml
  clean a.sh a.yaml
}

@test "SPDX not at the start of a comment is a comment" {
  printf 'echo\n# see SPDX-License-Identifier: MIT\n' | fx a.sh
  flags a.sh 2
  printf 'fn f() {}\n// see SPDX-License-Identifier: MIT\n' | fx a.rs
  flags a.rs 2
  printf '<a/>\n<!-- see SPDX-License-Identifier: MIT -->\n' | fx a.xml
  flags a.xml 2
}

@test ".base/ is excluded" {
  printf '# vendored\n' | fx .base/x.sh
  printf '// vendored\n' | fx .base/y.rs
  clean .base/x.sh ./.base/y.rs
}

@test "other file types are ignored" {
  printf '# Title\n' | fx README.md
  printf '# x\n' | fx .gitignore
  clean README.md .gitignore
}

@test "file list from stdin; clean files exit 0" {
  printf 'fn f() {}\n' | fx a.rs
  printf 'echo hi\n' | fx a.sh
  run sh -c "printf 'a.rs\na.sh\n' | sh '${LINT}'"
  echo "${output}"
  [ "${status}" -eq 0 ]
}

@test "file list from stdin; findings across files, exit 1" {
  printf '// x\n' | fx a.rs
  printf '# y\n' | fx a.sh
  run sh -c "printf 'a.rs\na.sh\n' | sh '${LINT}'"
  echo "${output}"
  [ "${status}" -eq 1 ]
  [[ "${output}" == *"a.rs:1:"* ]]
  [[ "${output}" == *"a.sh:1:"* ]]
}

@test "empty file list exits 2" {
  run sh -c "printf '' | sh '${LINT}'"
  echo "exit=${status}"
  echo "${output}"
  [ "${status}" -eq 2 ]
}

@test "missing file exits 2" {
  run sh "${LINT}" nope.sh
  echo "${output}"
  [ "${status}" -eq 2 ]
}
