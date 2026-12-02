# syntax=docker/dockerfile:1.7
# ------------------------------------------------------------------------------
# Phobos multi-stage container for reproducible dev / build / test.
#
# Stages:
#   base    - uv-managed Python 3.13 on bookworm-slim (uv preinstalled at
#             /usr/local/bin/uv; no host-side install needed).
#   sys     - adds the apt libraries Blender's runtime needs headlessly.
#   dev     - `uv sync` against pyproject.toml (installs phobos editable).
#   test    - adds Blender 5.3.0 + a smoke-test recipe.
#   dist    - builds the wheel + extension zip; default final stage.
#
# Build a specific stage:
#   podman build --target dev  -t phobos-dev:latest  .
#   podman build --target test -t phobos-test:latest .
#   podman build --target dist -t phobos-dist:latest .
#
# Pure-Python recipes use phobos-dev:latest; recipes that shell out to
# Blender use phobos-test:latest.
# ------------------------------------------------------------------------------

ARG UV_BASE=ghcr.io/astral-sh/uv:python3.13-bookworm-slim
FROM ${UV_BASE} AS base

ENV UV_LINK_MODE=copy \
    UV_COMPILE_BYTECODE=1 \
    UV_PYTHON_DOWNLOADS=never \
    PYTHONDONTWRITEBYTECODE=1

# ----- sys: apt libs for Blender's headless runtime -------------------------
FROM base AS sys

RUN apt-get update \
 && apt-get install --no-install-recommends -y \
      libxkbcommon0 libxkbcommon-x11-0 libxcb-cursor0 libxcb-icccm4 \
      libxcb-image0 libxcb-keysyms1 libxcb-randr0 libxcb-render-util0 \
      libxcb-shape0 libxcb-xfixes0 libxcb-xkb1 libxext6 libxfixes3 \
      libxi6 libxrender1 libxshmfence1 libxrandr2 \
      libsm6 libice6 libfontconfig1 libfreetype6 \
      libgl1 libglib2.0-0 \
      ca-certificates curl xz-utils tini \
 && rm -rf /var/lib/apt/lists/*

# ----- dev: editable install -------------------------------------------------
FROM sys AS dev

WORKDIR /app

# Cache the uv resolution layer.
COPY pyproject.toml uv.lock* ./
RUN --mount=type=cache,target=/root/.cache/uv \
    (test -f uv.lock && uv sync --frozen --all-extras) || uv sync --all-extras

COPY . .

# ----- test: Blender 5.3.0 + smoke test -------------------------------------
FROM dev AS test

ARG BLENDER_VERSION=5.3.0
ENV BLENDER_VERSION=${BLENDER_VERSION}

RUN set -eux \
 && mkdir -p /opt/blender-tmp && cd /opt/blender-tmp \
 && curl -fL --retry 3 -o blender.tar.xz \
      "https://download.blender.org/release/Blender5.3/blender-${BLENDER_VERSION}-linux-x64.tar.xz" \
 && tar -xJf blender.tar.xz \
 && mv blender-${BLENDER_VERSION}-linux-x64 /opt/blender \
 && ln -sf /opt/blender/blender /usr/local/bin/blender \
 && rm -rf /opt/blender-tmp

COPY scripts/smoke_test.py /app/scripts/smoke_test.py

# ----- dist: build the wheel + extension zip --------------------------------
FROM dev AS dist

RUN --mount=type=cache,target=/root/.cache/uv \
    --mount=type=cache,target=/root/.cache/pip \
    set -eux \
 && uv build --wheel --out-dir dist/wheels/ \
 && uv run python build_extension.py \
 && ls -lh dist/

CMD ["bash"]
