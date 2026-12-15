#!/usr/bin/env bash
set -euo pipefail
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
for run in first second; do
    cargo run --release -p mask_geometry_core --example scope -- "$tmp/$run" "$tmp/$run"
done
diff -u "$tmp/first/trials.csv" "$tmp/second/trials.csv"
diff -u scope/table.md "$tmp/first/table.md"
python3 - "$tmp/readme.md" <<'PY'
from pathlib import Path
import re
import sys

text = Path("README.md").read_text()
for heading, end in [("## 適用範圍", r"^#{1,2} "), ("### 實測結果", r"^#{1,3} ")]:
    parts = re.split("^" + heading + "$", text, flags=re.M)
    if len(parts) != 2:
        sys.exit(f"expected exactly one {heading}")
    text = re.split(end, parts[1], maxsplit=1, flags=re.M)[0]
Path(sys.argv[1]).write_text(text.strip("\n") + "\n")
PY
diff -u scope/table.md "$tmp/readme.md"
python3 test/adaptive_scope.py "$tmp/first/trials.csv"
