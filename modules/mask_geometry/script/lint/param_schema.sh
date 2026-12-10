#!/bin/sh
here=$(dirname "$0")
exec python3 -I "$here/param_schema.py" "$@"
