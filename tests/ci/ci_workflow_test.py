import glob
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

import yaml

try:
    import tomllib
except ImportError:
    import tomli as tomllib

RUNTIME_IMAGE = "ros:humble-ros-core"
MASK_DOCKERFILE = "modules/mask_geometry/Dockerfile"
BASE_VERSION = "v0.43.0-rc9"
WORKER = "ycpss91255-lab/base/.github/workflows/build-worker.yaml@" + BASE_VERSION
RUST_BASE = "ghcr.io/ycpss91255-lab/ros_node-rs:v0.1.0-rc3-rust-base"
MAIN = ".github/workflows/main.yaml"

results = []


def check(desc, fn):
    try:
        ok, why = fn()
    except Exception as e:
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
    m = re.search(r"\$\{\{\s*matrix\.([A-Za-z_][A-Za-z0-9_-]*)\s*\}\}", str(expr))
    return m.group(1) if m else None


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
    want = ["@basename", "prefix:docker_", "suffix:_ws"]
    fixed = [r for r in rules if r.startswith("string:")]
    return rules == want and not fixed, "image rules are %r, want %r" % (rules, want)


def t_root_justfile():
    with open("justfile", encoding="utf-8") as f:
        text = f.read()
    missing = [r for r in ("test", "lint") if not re.search(r"^%s\s*:" % r, text, re.M)]
    return not missing, "root justfile lacks recipes %s" % missing


PROBE_MODULE = "zz_ci_probe_module"

STUB = """#!/bin/sh
{ echo "CALL $(pwd)"; for a in "$@"; do echo "ARG $a"; done; echo END; } >> "$CALL_LOG"
"""


def recipe_body(text, recipe):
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
                f.write("test:\n    true\nlint:\n    true\ne2e:\n    true\n")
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


def t_root_recipes_cover_modules(recipes=("test", "lint")):
    errs = []
    for recipe in recipes:
        missed, why = run_recipe(recipe)
        if missed is None:
            errs.append(why)
        elif missed:
            errs.append("root `just %s` does not run `%s` of modules %s (%s is a probe added for this "
                        "check: list modules/* instead of naming them)" % (recipe, recipe, missed, PROBE_MODULE))
    return not errs, "; ".join(errs)


def t_module_e2e():
    errs = []
    for path in sorted(glob.glob("modules/*/justfile")):
        with open(path, encoding="utf-8") as f:
            body = recipe_body(f.read(), "e2e")
        if not body:
            errs.append("%s lacks e2e" % path)
        elif path == "modules/mask_geometry/justfile" and not any("script/e2e.sh" in line for line in body):
            errs.append("%s e2e must invoke the entry point tested by bats" % path)
    return not errs, "; ".join(errs)


def stages(text, overrides=None):
    args = {}
    out = []
    seen_from = False
    for line in text.splitlines():
        s = line.strip()
        m = re.match(r"ARG\s+([A-Za-z_][A-Za-z0-9_]*)(?:=(.*))?$", s, re.I)
        if m and not seen_from:
            default = (m.group(2) or "").strip().strip('"')
            args[m.group(1)] = (overrides or {}).get(m.group(1), default)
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


def t_runtime_stages():
    with open(MASK_DOCKERFILE, encoding="utf-8") as f:
        text = f.read()
    names = {n: b for b, n in stages(text)}
    missing = sorted({"runtime", "runtime-test"} - names.keys())
    if missing:
        return False, "missing stages: " + ", ".join(missing)
    if names["runtime-test"] != "runtime":
        return False, "runtime-test is FROM " + names["runtime-test"]
    for overrides, expected in [({}, RUNTIME_IMAGE), ({"RUNTIME_IMAGE": "probe"}, "probe")]:
        parents = {n: b for b, n in stages(text, overrides) if n}
        root = "runtime"
        seen = set()
        while root in parents:
            if root in seen or root in {"devel-base", "devel", "devel-test", "builder", "rust-base"}:
                return False, "invalid runtime ancestor: " + root
            seen.add(root)
            root = parents[root]
        if root != expected:
            return False, "runtime root %s, expected %s" % (root, expected)
    return True, ""


def t_runtime_arg():
    with open(MASK_DOCKERFILE, encoding="utf-8") as f:
        header = re.split(r"^\s*FROM\s", f.read(), maxsplit=1, flags=re.M | re.I)[0]
    values = re.findall(r'^\s*ARG\s+RUNTIME_IMAGE=(\S+)\s*$', header, re.M | re.I)
    return [v.strip('"') for v in values] == [RUNTIME_IMAGE], "global ARG RUNTIME_IMAGE: %s" % values


def t_setup_runtime_image():
    with open("setup.toml", "rb") as f:
        args = tomllib.load(f)["build"]["args"]
    values = [arg.get("value") for arg in args if arg.get("key") == "RUNTIME_IMAGE"]
    return values == [RUNTIME_IMAGE], "setup.toml RUNTIME_IMAGE: %s" % values


def t_ci_runtime_image():
    builds = build_jobs(load_main())
    if not builds:
        return False, "no build-worker job"
    errs = []
    for name, job in builds.items():
        inputs = job.get("with", {})
        args = inputs.get("build_args", "").splitlines()
        values = [line.strip() for line in args if line.strip().startswith("RUNTIME_IMAGE=")]
        if values != ["RUNTIME_IMAGE=" + RUNTIME_IMAGE]:
            errs.append("%s build_args RUNTIME_IMAGE: %s" % (name, values))
        if inputs.get("build_runtime", True) is False:
            errs.append("%s disables runtime builds" % name)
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


def docker_runs(path):
    with open(path, encoding="utf-8") as fh:
        text = re.sub(r"\\\n", " ", fh.read())
    out = []
    for line in text.splitlines():
        for m in re.finditer(r"\bdocker\s+run\b", line):
            out.append(re.split(r"\s(?:&&|\|\||;|\|)\s", line[m.end():])[0])
    return out


NETWORK_NONE = r"(^|\s)--network(\s+|=)none(\s|$)"
FETCH_ONLY = r"\s(\S*script/in_env\.sh\s+)?cargo\s+fetch\s+--locked\s*$"
OFFLINE = r"(^|\s)(-e|--env)(\s+|=)[\"']?CARGO_NET_OFFLINE=true[\"']?(\s|$)"


def justfile_runs():
    files = ["justfile"] + sorted(glob.glob("modules/*/justfile"))
    runs = [(f, args) for f in files for args in docker_runs(f)]
    if not runs:
        raise ValueError("no docker run in %s" % files)
    return runs


def short(args):
    return " ".join(args.split())[:60]


def t_docker_run_network_none():
    errs = ["%s: docker run %s" % (f, short(a)) for f, a in justfile_runs()
            if not re.search(NETWORK_NONE, a) and not re.search(FETCH_ONLY, a)]
    return not errs, "docker run without --network none (only a cargo fetch --locked run may skip it): %s" % (
        "; ".join(errs))


def t_offline_runs_cargo_offline():
    runs = [(f, a) for f, a in justfile_runs()
            if re.search(NETWORK_NONE, a) and re.search(r"(^|\s)\S*script/in_env\.sh(\s|$)", a)]
    if not runs:
        return False, "no docker run with --network none runs script/in_env.sh"
    errs = ["%s: docker run %s" % (f, short(a)) for f, a in runs if not re.search(OFFLINE, a)]
    return not errs, "--network none run of script/in_env.sh without CARGO_NET_OFFLINE=true: %s" % (
        "; ".join(errs))


IPC_PRIVATE = r"(^|\s)--ipc(\s+|=)private(\s|$)"


def t_module_docker_run_ipc_private():
    files = sorted(glob.glob("modules/*/justfile"))
    runs = [(f, a) for f in files for a in docker_runs(f)]
    if not runs:
        return False, "no docker run in %s" % files
    errs = ["%s: docker run %s" % (f, short(a)) for f, a in runs if not re.search(IPC_PRIVATE, a)]
    return not errs, "module docker run without --ipc private: %s" % "; ".join(errs)


def toml_section(text, name):
    out = {}
    cur = None
    for line in text.splitlines():
        s = line.strip()
        if not s or s.startswith("#"):
            continue
        h = re.fullmatch(r"\[\s*(\"[^\"]*\"|[^\[\]\s]+)\s*\]", s)
        if h:
            cur = h.group(1).strip('"')
            continue
        if s.startswith("["):
            cur = None
            continue
        kv = re.fullmatch(r'(\"[^\"]*\"|[A-Za-z0-9_.-]+)\s*=\s*(.*)', s)
        if cur == name and kv:
            out[kv.group(1).strip('"')] = kv.group(2).strip()
    return out


def t_setup_toml_devel_test_ipc_private():
    with open("setup.toml", encoding="utf-8") as f:
        sec = toml_section(f.read(), "stage:devel-test")
    got = sec.get("network.ipc")
    return got == '"private"', '["stage:devel-test"] "network.ipc" is %s, want "private"' % got


TAG_BRANCHES = ["main", "test/15-image-tag", "feat/Upper_Case.v2", "fix/a+b@c,d#e", "Long/" + "Branch-" * 30,
                "+x", "#x", '"q', "分支", "測試"]
COLLIDE_BRANCHES = ["a/b", "a-b", "a{b", "long/" + "c" * 140 + "1", "long/" + "c" * 140 + "2"]
OVERRIDE_TAG = "ci-probe-override:custom_tag"
REPO_COMPONENT = r"[a-z0-9]+(?:(?:[._]|__|-+)[a-z0-9]+)*"
DOCKER_REF = re.compile(r"(?:%s)(?:/%s)*(?::([A-Za-z0-9_][A-Za-z0-9_.-]{0,127}))?" % (REPO_COMPONENT, REPO_COMPONENT))
GIT_ENV = {"GIT_CONFIG_NOSYSTEM": "1", "GIT_AUTHOR_NAME": "probe", "GIT_AUTHOR_EMAIL": "probe@invalid",
           "GIT_COMMITTER_NAME": "probe", "GIT_COMMITTER_EMAIL": "probe@invalid"}


def image_justfiles():
    files = []
    for f in sorted(glob.glob("modules/*/justfile")):
        with open(f, encoding="utf-8") as fh:
            if re.search(r"\bdocker\s+build\b", fh.read()):
                files.append(f)
    if not files:
        raise ValueError("no modules/*/justfile runs docker build")
    return files


def just_bin():
    j = shutil.which("just")
    if not j:
        raise RuntimeError("just is not on PATH inside the test container (module justfiles are evaluated with real just)")
    return j


def docker_calls(log):
    with open(log) as f:
        text = f.read()
    calls = []
    for block in text.split("END\n"):
        args = [l[4:] for l in block.splitlines() if l.startswith("ARG ")]
        if args:
            calls.append(args)
    return calls


def stub_run_images(jf, cwd, env, overrides):
    just = just_bin()
    r = subprocess.run([just, "-f", jf, "--dump", "--dump-format", "json"], cwd=cwd, env=env,
                       capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError("just --dump failed: %s" % r.stderr.strip())
    log = env["CALL_LOG"]
    builds, runs = [], []
    for name, rec in sorted(json.loads(r.stdout)["recipes"].items()):
        args = ["x" for p in rec.get("parameters") or [] if p.get("default") is None and p.get("kind") != "star"]
        open(log, "w").close()
        r = subprocess.run([just, "-f", jf] + overrides + [name] + args, cwd=cwd, env=env,
                           capture_output=True, text=True, timeout=120)
        if r.returncode != 0:
            raise RuntimeError("just %s failed with docker stubbed: %s" % (name, r.stderr.strip()[-300:]))
        for t in docker_calls(log):
            if t[:1] == ["build"]:
                builds += [t[i + 1] for i, a in enumerate(t[:-1]) if a in ("-t", "--tag")]
                builds += [a.split("=", 1)[1] for a in t if a.startswith("--tag=")]
            elif t[:1] == ["run"]:
                runs.append(t)
    return builds, runs


def git(repo, env, *args):
    r = subprocess.run(["git", "-C", repo] + list(args), env=env, capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError("git %s failed: %s" % (" ".join(args), r.stderr.strip()))
    return r.stdout.strip()


def tag_probe(overrides=(), branches=TAG_BRANCHES):
    out = {}
    for f in image_justfiles():
        tmp = os.path.realpath(tempfile.mkdtemp(prefix="ci_image_tag_probe_"))
        try:
            bindir = os.path.join(tmp, ".stubbin")
            os.makedirs(bindir)
            with open(os.path.join(bindir, "docker"), "w") as fh:
                fh.write(STUB)
            os.chmod(os.path.join(bindir, "docker"), 0o755)
            env = dict(os.environ, HOME=tmp, CALL_LOG=os.path.join(tmp, ".calls.log"),
                       PATH=bindir + os.pathsep + os.environ.get("PATH", ""), **GIT_ENV)
            with open(os.path.join(tmp, ".gitignore"), "w") as fh:
                fh.write("/.stubbin/\n/.calls.log\n")
            os.makedirs(os.path.join(tmp, os.path.dirname(f)))
            shutil.copy(f, os.path.join(tmp, f))
            jf = os.path.join(tmp, f)
            git(tmp, env, "init", "-q", "-b", branches[0])
            git(tmp, env, "add", "-A")
            git(tmp, env, "commit", "-q", "-m", "probe")
            states = {}
            for b in branches:
                if b != branches[0]:
                    git(tmp, env, "checkout", "-q", "-b", b)
                states[b] = stub_run_images(jf, os.path.dirname(jf), env, list(overrides))
            git(tmp, env, "checkout", "-q", "--detach", "HEAD")
            states["(detached HEAD)"] = stub_run_images(jf, os.path.dirname(jf), env, list(overrides))
            out[f] = states
        finally:
            shutil.rmtree(tmp, ignore_errors=True)
    return out


def single_build_tag(builds):
    tags = sorted(set(builds))
    if len(tags) != 1:
        raise ValueError("want exactly one docker build -t tag, got %s" % tags)
    return tags[0]


def t_image_tag_per_branch():
    errs = []
    for f, states in tag_probe().items():
        tags = {s: single_build_tag(b) for s, (b, _) in states.items()}
        seen = {}
        for s, t in tags.items():
            seen.setdefault(t, []).append(s)
        clash = [v for v in seen.values() if len(v) > 1]
        if clash:
            errs.append("%s: branches share a test image tag: %s" % (
                f, "; ".join("%s -> %s" % (v, tags[v[0]]) for v in clash)))
        if "15-image-tag" not in tags["test/15-image-tag"].lower():
            errs.append("%s: tag %r on branch test/15-image-tag does not carry the branch name" % (
                f, tags["test/15-image-tag"]))
    return not errs, "; ".join(errs)


def t_image_tag_no_sanitize_clash():
    errs = []
    for f, states in tag_probe(branches=COLLIDE_BRANCHES).items():
        states.pop("(detached HEAD)", None)
        tags = {s: single_build_tag(b) for s, (b, _) in states.items()}
        seen = {}
        for s, t in tags.items():
            seen.setdefault(t, []).append(s)
        clash = [v for v in seen.values() if len(v) > 1]
        if clash:
            errs.append("%s: branches equal after sanitizing or in their first 128 characters share a tag: %s" % (
                f, "; ".join("%s -> %s" % ([b[:20] for b in v], tags[v[0]][:60]) for v in clash)))
        bad = [t for t in tags.values() if len(t) > 255 or not DOCKER_REF.fullmatch(t)]
        if bad:
            errs.append("%s: invalid docker image references %s" % (f, bad))
    return not errs, "; ".join(errs)


def t_image_tag_valid():
    errs = []
    for f, states in tag_probe().items():
        for s, (b, _) in states.items():
            t = single_build_tag(b)
            if len(t) > 255 or not DOCKER_REF.fullmatch(t):
                errs.append("%s: branch %s gives invalid docker image reference %r" % (f, s[:40], t))
    return not errs, "; ".join(errs)


def t_image_tag_override():
    errs = []
    for f, states in tag_probe(["image=" + OVERRIDE_TAG]).items():
        for s, (b, runs) in states.items():
            if sorted(set(b)) != [OVERRIDE_TAG]:
                errs.append("%s: `just image=%s` on %s builds %s" % (f, OVERRIDE_TAG, s[:40], sorted(set(b))))
            if not runs or any(OVERRIDE_TAG not in r for r in runs):
                errs.append("%s: `just image=%s` on %s does not run the override image" % (f, OVERRIDE_TAG, s[:40]))
    return not errs, "; ".join(errs)


def t_image_tag_build_run_same():
    errs = []
    for f, states in tag_probe().items():
        for s, (b, runs) in states.items():
            t = single_build_tag(b)
            if not runs:
                errs.append("%s: no docker run" % f)
            bad = [" ".join(r)[:60] for r in runs if t not in r]
            if bad:
                errs.append("%s: on %s docker run does not use the built tag %r: %s" % (f, s[:40], t, bad))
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
    ("setup.toml image rules are @basename, prefix:docker_, suffix:_ws with no string: rule", t_setup_toml_image_rule),
    ("root justfile has test and lint", t_root_justfile),
    ("root just test / lint run every modules/*/justfile (probe module added)", t_root_recipes_cover_modules),
    ("root just e2e runs every modules/*/justfile (probe module added)",
     lambda: t_root_recipes_cover_modules(("e2e",))),
    ("module justfiles have e2e and mask_geometry runs script/e2e.sh", t_module_e2e),
    ("module Dockerfiles: devel, devel-test FROM devel, test-tools, runtime pair", t_stages),
    ("mask_geometry: runtime starts FROM RUNTIME_IMAGE and runtime-test FROM runtime", t_runtime_stages),
    ("mask_geometry: global ARG RUNTIME_IMAGE defaults to " + RUNTIME_IMAGE, t_runtime_arg),
    ("setup.toml build.args sets RUNTIME_IMAGE to " + RUNTIME_IMAGE, t_setup_runtime_image),
    ("build-worker builds runtime with RUNTIME_IMAGE=" + RUNTIME_IMAGE, t_ci_runtime_image),
    ("module Dockerfiles build on " + RUST_BASE, t_rust_base),
    ("module Dockerfiles: COPY sources exist in the module build context", t_copy_sources_in_context),
    ("every docker run in the root and modules/*/justfile has --network none, except a cargo fetch --locked run",
     t_docker_run_network_none),
    ("--network none runs of script/in_env.sh set CARGO_NET_OFFLINE=true", t_offline_runs_cargo_offline),
    ("every docker run in modules/*/justfile has --ipc private", t_module_docker_run_ipc_private),
    ('setup.toml ["stage:devel-test"] sets "network.ipc" = "private"', t_setup_toml_devel_test_ipc_private),
    ("module test image tag differs per branch / detached HEAD and carries the branch name", t_image_tag_per_branch),
    ("module test image tags differ for branches equal after sanitizing (a/b, a-b, a{b) or in their first "
     "128 characters", t_image_tag_no_sanitize_clash),
    ("module test image tag is a valid docker reference for any branch name", t_image_tag_valid),
    ("module test image tag can be overridden with just image=<tag>", t_image_tag_override),
    ("module docker build and docker run use the same test image tag", t_image_tag_build_run_same),
]

if __name__ == "__main__":
    for desc, fn in CHECKS:
        check(desc, fn)
    failed = results.count(False)
    print("%d checks, %d failed" % (len(results), failed))
    sys.exit(1 if failed else 0)
