"""Validate ROS 2 param files against their JSON Schema (ros_node-rs#2).

Called by param_schema.sh; see that file for the interface.
Exit: 0 valid, 1 schema violation (or missing schema in --repo mode),
2 usage error / missing file / unparsable YAML or JSON / invalid schema.
"""

import glob
import json
import os
import sys

OK, INVALID, ERROR = 0, 1, 2

# A missing dependency is a tool error (2), not a schema violation (1).
try:
    import jsonschema
    import yaml
except ImportError as e:
    print("param_schema: %s (needs PyYAML and jsonschema;"
          " run in the devel-test image)" % e, file=sys.stderr)
    sys.exit(ERROR)


def err(msg):
    print(msg, file=sys.stderr)


def load(path, kind):
    """Return (data, None) or (None, message)."""
    try:
        with open(path, encoding="utf-8") as f:
            if kind == "yaml":
                return yaml.safe_load(f), None
            return json.load(f), None
    except FileNotFoundError:
        return None, "%s: no such file" % path
    except (yaml.YAMLError, json.JSONDecodeError, UnicodeDecodeError) as e:
        return None, "%s: cannot parse %s: %s" % (path, kind.upper(), e)
    except OSError as e:
        return None, "%s: %s" % (path, e)


def field_path(error):
    parts = [str(p) for p in error.absolute_path]
    return ".".join(parts) if parts else "(top level)"


def check(param_path, schema_path):
    params, msg = load(param_path, "yaml")
    if msg:
        err(msg)
        return ERROR
    schema, msg = load(schema_path, "json")
    if msg:
        err(msg)
        return ERROR
    try:
        cls = jsonschema.validators.validator_for(schema)
        cls.check_schema(schema)
        errors = sorted(
            cls(schema).iter_errors(params), key=lambda e: list(e.absolute_path)
        )
    except jsonschema.exceptions.SchemaError as e:
        err("%s: invalid schema: %s" % (schema_path, e.message))
        return ERROR
    except jsonschema.exceptions.RefResolutionError as e:
        err("%s: unresolvable $ref: %s" % (schema_path, e))
        return ERROR
    for e in errors:
        print("%s: %s: %s" % (param_path, field_path(e), e.message))
    return INVALID if errors else OK


def check_repo(repo):
    if not os.path.isdir(repo):
        err("%s: no such directory" % repo)
        return ERROR
    params = sorted(glob.glob(os.path.join(repo, "config", "*.param.yaml")))
    if not params:
        print("%s: no config/*.param.yaml to check" % repo)
        return OK
    rc = OK
    for p in params:
        node = os.path.basename(p)[: -len(".param.yaml")]
        schema = os.path.join(repo, "schema", node + ".schema.json")
        if not os.path.isfile(schema):
            print("%s: missing schema %s for node %s" % (p, schema, node))
            r = INVALID
        else:
            r = check(p, schema)
        rc = max(rc, r)
    return rc


def main(argv):
    if len(argv) == 2 and argv[0] == "--repo":
        return check_repo(argv[1])
    if len(argv) == 2 and not argv[0].startswith("-"):
        return check(argv[0], argv[1])
    err("usage: param_schema.sh <param.yaml> <schema.json>\n"
        "       param_schema.sh --repo <dir>")
    return ERROR


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
