# SPDX-License-Identifier: MIT
# Local preview build environment (x86_64, Mesa llvmpipe software GLES2).
# Builds the exact same C/GLES2 sources as on the KV260 and renders the
# screenshot tour offscreen via EGL surfaceless + PBuffer. Performance numbers
# from this container are meaningless for the Mali-400; only use it for visuals.
FROM ubuntu:24.04

RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
        build-essential pkg-config \
        libgbm-dev libegl-dev libgles-dev libdrm-dev \
        libegl-mesa0 libgl1-mesa-dri libgles2 \
        python3 python3-pil \
    && rm -rf /var/lib/apt/lists/*

ENV EGL_PLATFORM=surfaceless \
    LIBGL_ALWAYS_SOFTWARE=1 \
    GALLIUM_DRIVER=llvmpipe

WORKDIR /src
