#!/bin/sh
# Validate ROS 2 param files against their JSON Schema (ros_node-rs#2:
# "參數檔能通過 schema 驗證"). Schema format: Autoware style, draft-07
# (see the 參數 section of doc/node-spec.md).
#
# Usage:
#   script/lint/param_schema.sh <param.yaml> <schema.json>
#   script/lint/param_schema.sh --repo <dir>
#     checks every <dir>/config/<node>.param.yaml against
#     <dir>/schema/<node>.schema.json (a missing schema is a failure).
#
# Exit: 0 valid; 1 violation (prints "<file>: <field path>: <reason>" per
# violation, or the param file whose schema is missing); 2 usage error,
# missing file, unparsable YAML/JSON, or invalid schema.
#
# Needs python3 with PyYAML and jsonschema (devel-test image).
here=$(dirname "$0")
exec python3 -I "$here/param_schema.py" "$@"
