# ------------------------------------------------------------------------------
# Phobos Justfile. Top-level cross-cutting recipes; project-specific recipes
# live in phobos.just (loaded via `mod phobos`).
#
# Requires `just` (https://github.com/casey/just) and `podman` (or docker).
# ------------------------------------------------------------------------------

set shell := ["bash", "-uc"]

mod phobos

# Default: list recipes.
_default:
    @just --list

[doc("Build the dev container image (target=dev, tag=phobos-dev:latest)")]
build-dev:
    podman build --target dev -t phobos-dev:latest .

[doc("Build the test container image with Blender 5.3.0 (tag=phobos-test:latest)")]
build-test:
    podman build --target test -t phobos-test:latest .

[doc("Interactive shell in dev container (mounts repo read-write)")]
shell:
    podman run --rm -it -v "$(pwd)":/app:rw -w /app phobos-dev:latest bash

[doc("Remove .venv/, dist/, __pycache__/, *.egg-info")]
clean:
    rm -rf .venv dist build *.egg-info
    find . -type d -name __pycache__ -prune -exec rm -rf {} +
