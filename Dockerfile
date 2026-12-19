# syntax=docker/dockerfile:1

# gazebo-rs + PX4 SITL all-in-one image.
#
# Stage 1 builds the Rust/JSBSim/BeVy front-end on Debian bookworm. Stage 2 is
# the official PX4 development image (px4io/px4-dev, Ubuntu 24.04) with:
#   - PX4 SITL compiled from the matching release tag,
#   - a Python venv with JSBSim + NumPy + Pillow for python/jsbsim_bridge.py
#     and tools/fetch_imagery.py,
#   - the gazebo-rs release binary, terrain/aircraft assets and mission scripts.
#
# Quick start (see README.md for details):
#   docker build -t gazebo-rs-px4 .
#   docker run --rm -it --network host \
#       -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
#       gazebo-rs-px4 sim
#   docker run --rm --network host \
#       -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
#       gazebo-rs-px4 mission

ARG PX4_TAG=v1.18.0
ARG PX4_IMAGE=px4io/px4-dev
ARG RUST_IMAGE=rust:1.99-bookworm

# ---------------------------------------------------------------------------
# Stage 1: build gazebo-rs (release)
# ---------------------------------------------------------------------------
FROM ${RUST_IMAGE} AS rust-builder

ENV DEBIAN_FRONTEND=noninteractive

# System libraries needed to compile and link Bevy/winit/wgpu on Debian.
RUN apt-get update && apt-get install -y --no-install-recommends \
        pkg-config \
        libasound2-dev \
        libudev-dev \
        libx11-dev \
        libxcursor-dev \
        libxi-dev \
        libxrandr-dev \
        libxkbcommon-dev \
        libxkbcommon-x11-dev \
        libwayland-dev \
        wayland-protocols \
    && rm -rf /var/lib/apt/lists/*

# IMPORTANT: this must match the runtime path. The binary embeds
# CARGO_MANIFEST_DIR at compile time and resolves assets/, config/ and logs/
# from it (src/main.rs, src/fdm/jsbsim.rs).
WORKDIR /opt/gazebo-rs

COPY Cargo.toml Cargo.lock ./
COPY src ./src
COPY python ./python

ARG CARGO_BUILD_JOBS=6
RUN --mount=type=cache,target=/usr/local/cargo/registry \
    --mount=type=cache,target=/opt/gazebo-rs/target \
    cargo build --release --locked && \
    cp target/release/gazebo-rs /opt/gazebo-rs/gazebo-rs

# ---------------------------------------------------------------------------
# Stage 2: runtime - official PX4 image + PX4 SITL + gazebo-rs
# ---------------------------------------------------------------------------
FROM ${PX4_IMAGE}:${PX4_TAG} AS runtime

ARG PX4_TAG
ARG PX4_BUILD_JOBS=6

ENV DEBIAN_FRONTEND=noninteractive
ENV LANG=C.UTF-8
# The PX4 image sets DISPLAY=:99; our entrypoint then starts Xvfb (headless).
# Pass -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix to show the window.
ENV GZ_LOG_DIR=/opt/gazebo-rs/logs

# Runtime libraries for Bevy/wgpu/winit + Python venv. mesa-vulkan-drivers
# provides the llvmpipe (lavapipe) software Vulkan driver used when no GPU
# device is passed into the container; pass --device /dev/dri for hardware.
RUN apt-get update && apt-get install -y --no-install-recommends \
        libasound2t64 \
        libudev1 \
        libx11-6 \
        libxcursor1 \
        libxi6 \
        libxrandr2 \
        libxkbcommon0 \
        libxkbcommon-x11-0 \
        libwayland-client0 \
        libwayland-cursor0 \
        libwayland-egl1 \
        libvulkan1 \
        mesa-vulkan-drivers \
        libgl1 \
        libegl1 \
        libgles2 \
        xvfb \
        python3-venv \
    && rm -rf /var/lib/apt/lists/*

# PX4 SITL built from the same tag as the official base image. Only the small
# runtime tree (bin/, etc/, ROMFS/, rootfs/, events/) is kept - about 50 MB
# instead of the multi-GB source + build tree.
RUN git clone --depth 1 --branch "${PX4_TAG}" \
        --recurse-submodules --shallow-submodules \
        https://github.com/PX4/PX4-Autopilot.git /opt/px4-build && \
    cd /opt/px4-build && \
    make px4_sitl_default -j"${PX4_BUILD_JOBS}" && \
    mkdir -p /opt/px4 && \
    cp -a build/px4_sitl_default/bin \
          build/px4_sitl_default/etc \
          build/px4_sitl_default/ROMFS \
          build/px4_sitl_default/rootfs \
          build/px4_sitl_default/events /opt/px4/ && \
    rm -rf /opt/px4-build

# JSBSim venv. src/fdm/jsbsim.rs looks for <CARGO_MANIFEST_DIR>/.venv/bin/python.
# jsbsim 1.3.3 ships a manylinux cp312 wheel, matching the image's Python 3.12.
# rasterio + numpy + Pillow power tools/fetch_scene.py (per-home terrain
# generation at first launch).
RUN python3 -m venv /opt/gazebo-rs/.venv && \
    /opt/gazebo-rs/.venv/bin/pip install --no-cache-dir --upgrade pip && \
    /opt/gazebo-rs/.venv/bin/pip install --no-cache-dir \
        jsbsim==1.3.3 numpy pillow rasterio

# Application files. Config and assets are read from /opt/gazebo-rs (the
# compile-time manifest dir); mission/ and docker/ hold the scripts added for
# the container. Esri World Imagery derivatives are excluded by .dockerignore
# and generated on first launch (the Esri licence forbids redistribution).
WORKDIR /opt/gazebo-rs
COPY --from=rust-builder /opt/gazebo-rs/gazebo-rs /opt/gazebo-rs/gazebo-rs
COPY config ./config
COPY assets ./assets
COPY python ./python
COPY tools ./tools
COPY mission ./mission
COPY docker ./docker
RUN chmod +x /opt/gazebo-rs/gazebo-rs \
             /opt/gazebo-rs/docker/entrypoint.sh \
             /opt/gazebo-rs/mission/run_mission.sh \
             /opt/gazebo-rs/mission/sweep_land.py && \
    mkdir -p /opt/gazebo-rs/logs

# PX4 HIL sim API (TCP 4560), gazebo-rs status relay (TCP 18571),
# PX4 GCS/local MAVLink links (UDP) and gazebo-rs MAVLink input (UDP 14560).
EXPOSE 4560/tcp 18571/tcp 14560/udp 18570/udp 14540/udp 14550/udp

ENTRYPOINT ["/opt/gazebo-rs/docker/entrypoint.sh"]
CMD ["sim"]
