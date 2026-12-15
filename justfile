ci_image := "ghcr.io/ycpss91255-lab/ros_node-rs:v0.1.0-rc3-rust-base"
root := justfile_directory()

test:
    just -f "{{root}}/justfile" test-ci
    just -f "{{root}}/justfile" test-lint
    for j in "{{root}}"/modules/*/justfile; do just -f "$j" test || exit 1; done

e2e:
    for j in "{{root}}"/modules/*/justfile; do just -f "$j" e2e || exit 1; done

test-ci:
    docker run --rm --network none -u "$(id -u):$(id -g)" -v "{{root}}:/repo:ro" -w /repo \
        -v "$(command -v just):/usr/local/bin/just:ro" \
        {{ci_image}} python3 -I tests/ci/ci_workflow_test.py

lint:
    for j in "{{root}}"/modules/*/justfile; do just -f "$j" lint || exit 1; done
    just -f "{{root}}/justfile" lint-comments

test-lint:
    docker run --rm --network none -u "$(id -u):$(id -g)" -v "{{root}}:/repo:ro" -w /repo \
        --entrypoint bats "$(bash "{{root}}/.base/script/ci/testtools_image.sh" "{{root}}/.base")" tests/lint

lint-comments:
    files="$(git -C "{{root}}" ls-files)" && printf '%s\n' "$files" | docker run --rm -i --network none -u "$(id -u):$(id -g)" -v "{{root}}:/repo:ro" -w /repo \
        --entrypoint sh "$(bash "{{root}}/.base/script/ci/testtools_image.sh" "{{root}}/.base")" script/lint/no_comments.sh

scope:
    just -f "{{root}}/modules/mask_geometry/justfile" scope
