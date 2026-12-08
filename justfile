# Repo-level entry point. Everything runs inside Docker (workspace rule).
ci_image := "debian:bookworm-slim"
root := justfile_directory()

# CI workflow checks, then every module's tests.
test:
    just -f "{{root}}/justfile" test-ci
    just -f "{{root}}/modules/mask_geometry/justfile" test

# Static checks of .github/workflows/gate.yml (repo mounted read-only).
test-ci:
    docker run --rm -u "$(id -u):$(id -g)" -v "{{root}}:/repo:ro" -w /repo \
        {{ci_image}} bash tests/ci/gate_workflow_test.sh
