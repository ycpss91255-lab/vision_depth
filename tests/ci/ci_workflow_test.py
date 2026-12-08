"""Static checks of the repo's CI: the ros_node-rs template CI adapted to a
repo of several modules (coordinator decision A, vision_depth#1).

  .github/workflows/main.yaml
    - on: push (branches include main), pull_request, merge_group
    - job merge-group-trust (outputs.same_repo), as in the template
    - a build job: calls
      ycpss91255-lab/base/.github/workflows/build-worker.yaml@v0.43.0-rc9
      over a matrix of the modules (modules/* that have a Dockerfile, or a
      matrix computed by another job), with image_name and context_path
      taken from the matrix (context_path modules/<module>), platforms
      linux/amd64 + linux/arm64, merge_group_same_repo from
      merge-group-trust
    - a summary job whose check name is exactly `gate`: no `uses`, no
      `strategy`, `if:` exactly `always()` (with or without `${{ }}`;
      `!always()`, `always() && x` ... fail), needs the build job, fails unless every
      needed job succeeded, runs `just test` and `just lint`
  .github/workflows/gate.yml is gone (replaced by main.yaml)
  .base/.version is v0.43.0-rc9 (base imported as a subtree)
  setup.toml: the first [[image.rules]] is a fixed `string:` name that is
    not a name every repo in the workspace would share
  root justfile has `test` and `lint` recipes, and each of them runs that
    recipe of every modules/*/justfile: the recipe lines are run (sh) in a
    scratch copy of the repo layout under the system temp dir, holding the
    real modules plus one extra probe module, with `just` and `docker`
    replaced by stubs that log their calls; a module list written out by
    hand misses the probe. Nothing is created in the repo.
  each module Dockerfile: stages devel and devel-test (devel-test FROM
    devel), test-tools via ARG TEST_TOOLS_IMAGE, runtime and runtime-test
    both or neither, built on ghcr.io/ycpss91255-lab/ros_node-rs:main-rust-base;
    every COPY source (without --from) exists inside the module directory,
    the build context the worker is given (context_path)

Usage: python3 -I tests/ci/ci_workflow_test.py   (from the repo root)
Prints PASS/FAIL per check; exit 1 if any failed. Needs PyYAML.
"""

import glob
import os
import re
import shutil
import subprocess
import sys
import tempfile

import yaml

BASE_VERSION = "v0.43.0-rc9"
WORKER = "ycpss91255-lab/base/.github/workflows/build-worker.yaml@" + BASE_VERSION
RUST_BASE = "ghcr.io/ycpss91255-lab/ros_node-rs:main-rust-base"
MAIN = ".github/workflows/main.yaml"
# Names the default image rules give every repo under the workspace.
SHARED_NAMES = {"vision", "vision_ws", "src", "ros_node-rs", "base", "template"}

results = []


def check(desc, fn):
    try:
        ok, why = fn()
    except Exception as e:  # a missing file or key is a failure, not a crash
        ok, why = False, "%s: %s" % (type(e).__name__, e)
    results.append(ok)
    print("%s  %s%s" % ("PASS" if ok else "FAIL", desc, "" if ok or not why else "\n      " + why))


def load_main():
    with open(MAIN, encoding="utf-8") as f:
        wf = yaml.safe_load(f)
    if not isinstance(wf, dict):
        raise ValueError("%s is not a mapping" % MAIN)
    return wf


def triggers(wf):
    # PyYAML (YAML 1.1) reads the key `on` as True.
    on = wf.get("on", wf.get(True))
    if isinstance(on, str):
        return {on: None}
    if isinstance(on, list):
        return {k: None for k in on}
    return on or {}


def jobs(wf):
    return wf.get("jobs") or {}


def modules():
    return sorted(os.path.basename(os.path.dirname(p)) for p in glob.glob("modules/*/Dockerfile"))


def build_jobs(wf):
    return {k: j for k, j in jobs(wf).items() if isinstance(j, dict) and j.get("uses") == WORKER}


def gate_job(wf):
    found = [j for k, j in jobs(wf).items() if isinstance(j, dict) and (j.get("name") or k) == "gate"]
    return found[0] if len(found) == 1 else None


def needs(job):
    n = job.get("needs") or []
    return [n] if isinstance(n, str) else list(n)


def matrix_var(expr):
    """`matrix.<name>` referenced in a `${{ }}` expression, or None."""
    m = re.search(r"\$\{\{\s*matrix\.([A-Za-z_][A-Za-z0-9_-]*)\s*\}\}", str(expr))
    return m.group(1) if m else None


# ---- main.yaml ---------------------------------------------------------------

def t_main_exists():
    wf = load_main()
    return bool(jobs(wf)), "no jobs"


def t_triggers():
    on = triggers(load_main())
    push = on.get("push") or {}
    branches = push.get("branches") or [] if isinstance(push, dict) else []
    missing = [e for e in ("pull_request", "merge_group", "push") if e not in on]
    if missing:
        return False, "missing triggers: %s" % missing
    return "main" in branches, "push.branches %s lacks main" % branches


def t_gate_yml_gone():
    return not os.path.exists(".github/workflows/gate.yml"), "gate.yml still exists"


def t_merge_group_trust():
    j = jobs(load_main()).get("merge-group-trust")
    if not isinstance(j, dict):
        return False, "no job merge-group-trust"
    return "same_repo" in (j.get("outputs") or {}), "merge-group-trust has no outputs.same_repo"


def t_build_job_worker():
    b = build_jobs(load_main())
    return len(b) == 1, "jobs calling %s: %s (want exactly 1)" % (WORKER, sorted(b))


def the_build_job():
    b = build_jobs(load_main())
    if len(b) != 1:
        raise ValueError("want exactly one job calling %s, got %s" % (WORKER, sorted(b)))
    return next(iter(b.items()))


def t_build_matrix_is_modules():
    _, j = the_build_job()
    matrix = (j.get("strategy") or {}).get("matrix")
    if matrix is None:
        return False, "the build job has no strategy.matrix"
    var = matrix_var((j.get("with") or {}).get("context_path", ""))
    if var is None:
        return False, "with.context_path does not use a matrix value"
    if isinstance(matrix, str):
        # Computed by another job: ${{ fromJSON(needs.<job>.outputs.<x>) }}.
        m = re.search(r"needs\.([A-Za-z0-9_-]+)\.outputs", matrix)
        if not m:
            return False, "matrix %r is neither a list nor needs.<job>.outputs" % matrix
        return m.group(1) in needs(j), "matrix job %s is not in needs" % m.group(1)
    values = matrix.get(var)
    if not isinstance(values, list):
        return False, "matrix.%s is not a list: %r" % (var, values)
    return sorted(values) == modules(), "matrix.%s %s != modules with a Dockerfile %s" % (
        var, sorted(values), modules())


def t_build_inputs():
    _, j = the_build_job()
    w = j.get("with") or {}
    ctx, name = str(w.get("context_path", "")), str(w.get("image_name", ""))
    var = matrix_var(ctx)
    errs = []
    if not (var and re.fullmatch(r"modules/\$\{\{\s*matrix\.%s\s*\}\}/?" % re.escape(var), ctx)):
        errs.append("context_path %r is not modules/${{ matrix.<module> }}" % ctx)
    if matrix_var(name) != var:
        errs.append("image_name %r is not the same matrix value as context_path" % name)
    df = str(w.get("dockerfile_path", ""))
    if df and df.rstrip("/") not in (ctx.rstrip("/") + "/Dockerfile",):
        errs.append("dockerfile_path %r is not <context_path>/Dockerfile" % df)
    plats = sorted(p.strip() for p in str(w.get("platforms", "")).split(","))
    if plats != ["linux/amd64", "linux/arm64"]:
        errs.append("platforms %r" % w.get("platforms"))
    if "merge-group-trust" not in needs(j) or "needs.merge-group-trust.outputs.same_repo" not in str(
            w.get("merge_group_same_repo", "")):
        errs.append("merge_group_same_repo does not come from merge-group-trust")
    return not errs, "; ".join(errs)


def t_gate_job():
    wf = load_main()
    g = gate_job(wf)
    if g is None:
        return False, "no single job whose check name is exactly 'gate'"
    errs = []
    if "uses" in g:
        errs.append("gate calls a reusable workflow (check would be 'gate / ...')")
    if "strategy" in g:
        errs.append("gate has a strategy (matrix check names are 'gate (...)')")
    cond = re.sub(r"\s+", "", str(g.get("if", "")))
    m = re.fullmatch(r"\$\{\{(.*)\}\}", cond)
    if m:
        cond = m.group(1)
    if cond != "always()":
        errs.append("gate's `if` is %r, not exactly always()" % g.get("if"))
    bname, _ = the_build_job()
    if bname not in needs(g):
        errs.append("gate does not need %s" % bname)
    return not errs, "; ".join(errs)


def t_gate_steps():
    g = gate_job(load_main())
    if g is None:
        return False, "no gate job"
    runs = "\n".join(str(s.get("run", "")) for s in g.get("steps") or [])
    errs = []
    if "needs.*.result" not in yaml.safe_dump(g):
        errs.append("gate does not check needs.*.result")
    if not re.search(r"(^|\s)just test(\s|$)", runs):
        errs.append("gate does not run `just test`")
    if not re.search(r"(^|\s)just lint(\s|$)", runs):
        errs.append("gate does not run `just lint`")
    return not errs, "; ".join(errs)


# ---- repo files --------------------------------------------------------------

def t_base_version():
    with open(".base/.version", encoding="utf-8") as f:
        v = f.read().strip()
    return v == BASE_VERSION, ".base/.version is %r" % v


def t_base_subtree_tools():
    need = [".base/dist/script/base/just-version.sh", ".base/script/ci/install-just.sh"]
    missing = [p for p in need if not os.path.isfile(p)]
    return not missing, "missing %s" % missing


def t_setup_toml_image_rule():
    with open("setup.toml", encoding="utf-8") as f:
        text = f.read()
    rules = re.findall(r'^\s*rule\s*=\s*"([^"]*)"', text, re.M)
    if not rules:
        return False, "no [[image.rules]] rule"
    first = rules[0]
    if not first.startswith("string:"):
        return False, "first image rule %r is not a fixed string: name" % first
    name = first[len("string:"):]
    return name and name not in SHARED_NAMES, "image name %r is shared" % name


def t_root_justfile():
    with open("justfile", encoding="utf-8") as f:
        text = f.read()
    missing = [r for r in ("test", "lint") if not re.search(r"^%s\s*:" % r, text, re.M)]
    return not missing, "root justfile lacks recipes %s" % missing


PROBE_MODULE = "zz_ci_probe_module"

STUB = """#!/bin/sh
# Stub: log the call (cwd, then each argument on its own line), succeed.
{ echo "CALL $(pwd)"; for a in "$@"; do echo "ARG $a"; done; echo END; } >> "$CALL_LOG"
"""


def recipe_body(text, recipe):
    """Lines of `recipe` in a justfile (continuations joined), or None."""
    lines = text.splitlines()
    for i, line in enumerate(lines):
        if re.match(r"^@?%s(\s+[^:=]*)?:(?!=)" % re.escape(recipe), line):
            body = []
            for l in lines[i + 1:]:
                if l.strip() == "":
                    if body and body[-1].endswith("\\"):
                        continue
                    break
                if not l[:1].isspace():
                    break
                body.append(l.strip())
            joined, cur = [], ""
            for l in body:
                if l.startswith("#") and not cur and not l.startswith("#!"):
                    continue
                cur += l[:-1] + " " if l.endswith("\\") else l
                if not l.endswith("\\"):
                    joined.append(cur)
                    cur = ""
            return joined
    return None


def calls_module(log_text, tmp, module, recipe):
    """True if the log has a `just` call running `recipe` of module's justfile."""
    mdir = os.path.join(tmp, "modules", module)
    for block in log_text.split("END\n"):
        lines = block.splitlines()
        if not lines or not lines[0].startswith("CALL "):
            continue
        cwd = os.path.normpath(lines[0][5:])
        args = [l[4:] for l in lines[1:] if l.startswith("ARG ")]
        if recipe not in args:
            continue
        jf = None
        for i, a in enumerate(args):
            if a in ("-f", "--justfile") and i + 1 < len(args):
                jf = args[i + 1]
            elif a.startswith("--justfile="):
                jf = a.split("=", 1)[1]
            elif a in ("-d", "--working-directory") and i + 1 < len(args) and jf is None:
                jf = os.path.join(args[i + 1], "justfile")
        if jf is None:
            jf = os.path.join(cwd, "justfile")
        if os.path.normpath(os.path.join(cwd, jf)) == os.path.join(mdir, "justfile"):
            return True
    return False


def run_recipe(recipe):
    """Run the root `recipe` in a scratch layout with stubs; returns
    (missed modules, detail)."""
    with open("justfile", encoding="utf-8") as f:
        text = f.read()
    body = recipe_body(text, recipe)
    if not body:
        return None, "no recipe %s in the root justfile" % recipe
    variables = dict(re.findall(r'^([A-Za-z_][A-Za-z0-9_-]*)\s*:=\s*"([^"]*)"', text, re.M))
    real = sorted(os.path.basename(os.path.dirname(p)) for p in glob.glob("modules/*/justfile"))
    if not real:
        return None, "no modules/*/justfile"
    tmp = tempfile.mkdtemp(prefix="ci_justfile_probe_")
    try:
        tmp = os.path.realpath(tmp)
        for m in real + [PROBE_MODULE]:
            os.makedirs(os.path.join(tmp, "modules", m))
            with open(os.path.join(tmp, "modules", m, "justfile"), "w") as f:
                f.write("test:\n    true\nlint:\n    true\n")
        shutil.copy("justfile", os.path.join(tmp, "justfile"))
        bindir = os.path.join(tmp, ".stubbin")
        os.makedirs(bindir)
        for tool in ("just", "docker"):
            path = os.path.join(bindir, tool)
            with open(path, "w") as f:
                f.write(STUB)
            os.chmod(path, 0o755)
        log = os.path.join(tmp, ".calls.log")
        open(log, "w").close()
        env = dict(os.environ, PATH=bindir + os.pathsep + os.environ.get("PATH", ""), CALL_LOG=log)
        variables["root"] = tmp

        def interp(line):
            def one(m):
                expr = m.group(1).strip()
                if expr == "justfile_directory()":
                    return tmp
                return variables.get(expr, m.group(0))
            return re.sub(r"\{\{(.*?)\}\}", one, line)

        if body[0].startswith("#!"):
            script = os.path.join(tmp, ".recipe")
            with open(script, "w") as f:
                f.write("\n".join(interp(l) for l in body) + "\n")
            os.chmod(script, 0o755)
            cmds = [[script]]
        else:
            cmds = [["sh", "-cu", interp(l.lstrip("@-"))] for l in body]
        for cmd in cmds:
            r = subprocess.run(cmd, cwd=tmp, env=env, capture_output=True, text=True)
            if r.returncode != 0:
                return None, "recipe %s line failed under stubs: %s %s" % (recipe, cmd[-1], r.stderr.strip())
        with open(log) as f:
            calls = f.read()
        missed = [m for m in real + [PROBE_MODULE] if not calls_module(calls, tmp, m, recipe)]
        return missed, ""
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def t_root_recipes_cover_modules():
    errs = []
    for recipe in ("test", "lint"):
        missed, why = run_recipe(recipe)
        if missed is None:
            errs.append(why)
        elif missed:
            errs.append("root `just %s` does not run `%s` of modules %s (%s is a probe added for this "
                        "check: list modules/* instead of naming them)" % (recipe, recipe, missed, PROBE_MODULE))
    return not errs, "; ".join(errs)


# ---- module Dockerfiles --------------------------------------------------------

def stages(text):
    """[(base, name)] of every `FROM <base> AS <name>`; ARG defaults before
    the first FROM are substituted into <base>."""
    args = {}
    out = []
    seen_from = False
    for line in text.splitlines():
        s = line.strip()
        m = re.match(r"ARG\s+([A-Za-z_][A-Za-z0-9_]*)(?:=(.*))?$", s, re.I)
        if m and not seen_from:
            args[m.group(1)] = (m.group(2) or "").strip().strip('"')
        m = re.match(r"FROM\s+(?:--\S+\s+)*(\S+)(?:\s+AS\s+(\S+))?", s, re.I)
        if m:
            seen_from = True
            base = re.sub(r"\$\{?([A-Za-z_][A-Za-z0-9_]*)\}?",
                          lambda v: args.get(v.group(1), v.group(0)), m.group(1))
            out.append((base, (m.group(2) or "").lower()))
    return out


def module_dockerfiles():
    files = sorted(glob.glob("modules/*/Dockerfile"))
    if not files:
        raise ValueError("no modules/*/Dockerfile")
    return files


def t_stages():
    errs = []
    for f in module_dockerfiles():
        with open(f, encoding="utf-8") as fh:
            text = fh.read()
        st = stages(text)
        names = {n: b for b, n in st if n}
        for need in ("devel", "devel-test"):
            if need not in names:
                errs.append("%s: no stage %s" % (f, need))
        if names.get("devel-test") not in (None, "devel"):
            errs.append("%s: devel-test is FROM %s, not devel" % (f, names["devel-test"]))
        if ("runtime" in names) != ("runtime-test" in names):
            errs.append("%s: runtime and runtime-test must come together" % f)
        if not re.search(r"^\s*ARG\s+TEST_TOOLS_IMAGE\b", text, re.M | re.I) or \
                not re.search(r"FROM\s+\$\{?TEST_TOOLS_IMAGE\}?", text, re.I):
            errs.append("%s: no ARG TEST_TOOLS_IMAGE / FROM ${TEST_TOOLS_IMAGE}" % f)
    return not errs, "; ".join(errs)


def t_rust_base():
    errs = []
    for f in module_dockerfiles():
        with open(f, encoding="utf-8") as fh:
            bases = [b for b, _ in stages(fh.read())]
        if RUST_BASE not in bases:
            errs.append("%s: no stage built on %s (bases %s)" % (f, RUST_BASE, bases))
    return not errs, "; ".join(errs)


def t_copy_sources_in_context():
    """COPY / ADD sources without --from must exist in the module dir: the
    worker builds with context_path modules/<m>, so a path such as .base/...
    that only exists at the repo root is not in the context."""
    errs = []
    for f in module_dockerfiles():
        ctx = os.path.dirname(f)
        with open(f, encoding="utf-8") as fh:
            text = re.sub(r"\\\n", " ", fh.read())
        for line in text.splitlines():
            m = re.match(r"\s*(COPY|ADD)\s+(.*)$", line, re.I)
            if not m:
                continue
            words = m.group(2).split()
            if any(w.startswith("--from") for w in words):
                continue
            srcs = [w.strip('"') for w in words if not w.startswith("--")][:-1]
            for src in srcs:
                if "$" in src:
                    continue
                if not glob.glob(os.path.join(ctx, src)):
                    errs.append("%s: COPY source %s not in context %s" % (f, src, ctx))
    return not errs, "; ".join(errs)


CHECKS = [
    ("main.yaml exists and has jobs", t_main_exists),
    ("main.yaml triggers: push (main), pull_request, merge_group", t_triggers),
    ("the temporary gate.yml is gone", t_gate_yml_gone),
    ("job merge-group-trust with outputs.same_repo", t_merge_group_trust),
    ("exactly one job calls build-worker@" + BASE_VERSION, t_build_job_worker),
    ("the build job's matrix is the modules (modules/*/Dockerfile)", t_build_matrix_is_modules),
    ("build inputs: context_path/image_name from the matrix, amd64+arm64, merge_group_same_repo",
     t_build_inputs),
    ("a job named exactly gate: no uses, no matrix, if exactly always(), needs the build", t_gate_job),
    ("gate checks needs.*.result and runs just test and just lint", t_gate_steps),
    (".base/.version is " + BASE_VERSION, t_base_version),
    (".base carries the just pin and installer the gate uses", t_base_subtree_tools),
    ("setup.toml first image rule is a fixed, non-shared name", t_setup_toml_image_rule),
    ("root justfile has test and lint", t_root_justfile),
    ("root just test / lint run every modules/*/justfile (probe module added)", t_root_recipes_cover_modules),
    ("module Dockerfiles: devel, devel-test FROM devel, test-tools, runtime pair", t_stages),
    ("module Dockerfiles build on " + RUST_BASE, t_rust_base),
    ("module Dockerfiles: COPY sources exist in the module build context", t_copy_sources_in_context),
]

if __name__ == "__main__":
    for desc, fn in CHECKS:
        check(desc, fn)
    failed = results.count(False)
    print("%d checks, %d failed" % (len(results), failed))
    sys.exit(1 if failed else 0)
