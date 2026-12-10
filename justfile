# Repo-level entry point. Everything runs inside Docker (workspace rule).
# python3 + PyYAML for tests/ci/ci_workflow_test.py.
ci_image := "ghcr.io/ycpss91255-lab/ros_node-rs:main-rust-base"
root := justfile_directory()

# CI workflow checks, then every module's tests.
test:
    just -f "{{root}}/justfile" test-ci
    just -f "{{root}}/justfile" test-lint
    for j in "{{root}}"/modules/*/justfile; do just -f "$j" test || exit 1; done

# Static checks of the CI (.github/workflows/main.yaml, .base, setup.toml,
# module Dockerfiles); repo mounted read-only.
test-ci:
    docker run --rm -u "$(id -u):$(id -g)" -v "{{root}}:/repo:ro" -w /repo \
        {{ci_image}} python3 -I tests/ci/ci_workflow_test.py

# Every module's lint (modules/*/justfile `lint`).
lint:
    for j in "{{root}}"/modules/*/justfile; do just -f "$j" lint || exit 1; done
    just -f "{{root}}/justfile" lint-comments

test-lint:
    docker run --rm -u "$(id -u):$(id -g)" -v "{{root}}:/repo:ro" -w /repo \
        --entrypoint bats "$(bash "{{root}}/.base/script/ci/testtools_image.sh" "{{root}}/.base")" tests/lint

lint-comments:
    git -C "{{root}}" ls-files | docker run --rm -i -u "$(id -u):$(id -g)" -v "{{root}}:/repo:ro" -w /repo \
        --entrypoint sh "$(bash "{{root}}/.base/script/ci/testtools_image.sh" "{{root}}/.base")" script/lint/no_comments.sh
