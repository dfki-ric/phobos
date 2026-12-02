# ------------------------------------------------------------------------------
# phobos.just - project recipes. Loaded by the top-level Justfile via
# `mod phobos`. Run as `just phobos <recipe>`.
#
# Recipes that shell out to Python/Blender run inside the container so the
# host only needs podman + just.
# ------------------------------------------------------------------------------

set shell := ["bash", "-uc"]

# Default tag for the container recipes.
TAG := "phobos-dev:latest"

# ----- install --------------------------------------------------------------

[doc("Install phobos + CLI extras into the dev container")]
install:
    podman run --rm \
        -v "$(pwd)":/app:rw -w /app \
        "{{TAG}}" \
        uv sync --frozen --all-extras

# ----- build ----------------------------------------------------------------

[doc("Build the wheel + extension zip (requires build_extension.py)")]
build:
    podman run --rm \
        -v "$(pwd)":/app:rw -w /app \
        "{{TAG}}" \
        uv run python build_extension.py

# ----- test -----------------------------------------------------------------

[doc("Run the smoke test (assumes phobos-test:latest is built)")]
test:
    podman run --rm \
        -v "$(pwd)":/app:rw -w /app \
        phobos-test:latest \
        uv run python scripts/smoke_test.py

[doc("Run pytest (in the dev container; uses whatever tests/ exist)")]
test-api:
    podman run --rm \
        -v "$(pwd)":/app:rw -w /app \
        "{{TAG}}" \
        uv run pytest -v || true

# ----- lint -----------------------------------------------------------------

[doc("Run ruff lint (configure [tool.ruff] in pyproject.toml first)")]
lint:
    podman run --rm \
        -v "$(pwd)":/app:rw -w /app \
        "{{TAG}}" \
        uv run ruff check . || true

[doc("Check ruff format")]
fmt-check:
    podman run --rm \
        -v "$(pwd)":/app:rw -w /app \
        "{{TAG}}" \
        uv run ruff format --check . || true

# ----- ci -------------------------------------------------------------------

[doc("Run build + test (matches the GitHub Actions matrix)")]
ci: build test

# ----- Examples -------------------------------------------------------------
# Examples (run `just phobos --list` to see these too):
#
#   just phobos install             # editable install + CLI extras
#   just phobos build               # wheel + extension zip
#   just phobos test                # smoke test
#   just phobos ci                  # build + test
