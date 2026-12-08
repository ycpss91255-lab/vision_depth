# Repo-level entry point. Everything runs inside Docker (workspace rule).
# python3 + PyYAML for tests/ci/ci_workflow_test.py.
ci_image := "ghcr.io/ycpss91255-lab/ros_node-rs:main-rust-base"
root := justfile_directory()

# CI workflow checks, then every module's tests.
test:
    just -f "{{root}}/justfile" test-ci
    just -f "{{root}}/modules/mask_geometry/justfile" test

# Static checks of the CI (.github/workflows/main.yaml, .base, setup.toml,
# module Dockerfiles); repo mounted read-only.
test-ci:
    docker run --rm -u "$(id -u):$(id -g)" -v "{{root}}:/repo:ro" -w /repo \
        {{ci_image}} python3 -I tests/ci/ci_workflow_test.py

# Every module's lint (clippy, rustfmt, no parameter default in code).
lint:
    just -f "{{root}}/modules/mask_geometry/justfile" lint
