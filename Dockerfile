# syntax=docker/dockerfile:1.6
# =============================================================================
# Simulation-Platform overlay
# -----------------------------------------------------------------------------
# Built on top of `isaac-lab-ros2${DOCKER_NAME_SUFFIX}` (from IsaacLab's compose
# flow: `python docker/container.py build ros2`).
#
# This overlay adds the DDS + ZMQ bridge stack from Unitree's
# unitree_sim_isaaclab fork. Rationale:
#
#   - The VLA container has lerobot (numpy<2 ABI), and rclpy's executor fights
#     Isaac Sim's Kit event loop. We cannot put rclpy in either the VLA or the
#     sim's main process — but we still need sim<->client comms.
#   - Unitree solved this by talking CycloneDDS *directly* (via
#     unitree_sdk2_python, which is NOT rclpy) for control topics, and pyzmq
#     for image streams. That stack coexists with lerobot and with Kit fine.
#
# We bake the same deps so this image can drop straight into Unitree's
# bridge modules (dds/, image_server/, action_provider/, layeredcontrol/)
# at runtime via a bind-mount of unitree_sim_isaaclab/.
# =============================================================================

ARG DOCKER_NAME_SUFFIX=""
FROM isaac-lab-ros2${DOCKER_NAME_SUFFIX} AS sim-platform

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONUNBUFFERED=1

# Build deps for CycloneDDS (cmake + build-essential already present in base).
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    apt-get update && apt-get install -y --no-install-recommends \
      git-lfs \
      unzip \
    && rm -rf /var/lib/apt/lists/*

# -----------------------------------------------------------------------------
# CycloneDDS 0.10.x — same release Unitree validated against. Built from source
# so we get a clean install rooted at CYCLONEDDS_HOME (separate from the ROS2
# system cyclonedds shipped by ros-humble-rmw-cyclonedds-cpp, which is intended
# for rclpy's RMW layer and not unitree_sdk2_python's direct bindings).
# -----------------------------------------------------------------------------
ENV CYCLONEDDS_HOME=/opt/cyclonedds/install
RUN git clone --depth 1 -b releases/0.10.x \
      https://github.com/eclipse-cyclonedds/cyclonedds.git /opt/cyclonedds && \
    mkdir -p ${CYCLONEDDS_HOME} /opt/cyclonedds/build && \
    cd /opt/cyclonedds/build && \
    cmake .. \
      -DCMAKE_INSTALL_PREFIX=${CYCLONEDDS_HOME} \
      -DCMAKE_BUILD_TYPE=Release && \
    cmake --build . --target install -- -j"$(nproc)" && \
    rm -rf /opt/cyclonedds/build

# Make CycloneDDS libs visible to the dynamic linker at runtime.
ENV LD_LIBRARY_PATH=${CYCLONEDDS_HOME}/lib:${LD_LIBRARY_PATH}

# -----------------------------------------------------------------------------
# unitree_sdk2_python — DDS-direct Python bindings (NOT rclpy). The import name
# inside the package is `unitree_sdk2py`. Installed into Isaac Sim's bundled
# Python so it's importable from the same interpreter `import isaaclab` uses.
# -----------------------------------------------------------------------------
RUN git clone --depth 1 https://github.com/unitreerobotics/unitree_sdk2_python.git \
      /opt/unitree_sdk2_python && \
    ${ISAACLAB_PATH}/isaaclab.sh -p -m pip install --no-cache-dir -e /opt/unitree_sdk2_python

# -----------------------------------------------------------------------------
# Runtime deps for Unitree's bridge modules (dds/, image_server/, etc.).
# Curated subset of unitree_sim_isaaclab/requirements.txt:
#   - pyzmq + msgpack-numpy : Python side of ZMQ image-server / gym bridge
#   - logging_mp            : their multi-process logging helper
#   - onnxruntime + onnx    : in case a policy gets loaded inside the sim
#   - aiortc + aiohttp      : Isaac Sim WebRTC livestream (headless --no_render)
# Excluded:
#   - rerun-sdk             : pulls numpy>=2; breaks Isaac Sim's ABI
#   - pynput                : interactive teleop; not needed for distributed eval
# -----------------------------------------------------------------------------
RUN ${ISAACLAB_PATH}/isaaclab.sh -p -m pip install --no-cache-dir \
      "pyzmq>=26" \
      "msgpack>=1.0" \
      "msgpack-numpy>=0.4.8" \
      "logging_mp==0.1.5" \
      "onnxruntime==1.22.1" \
      "onnx" \
      "aiortc" \
      "aiohttp"

# -----------------------------------------------------------------------------
# Backfill missing `isaaclab` core install.
#
# isaac-lab-ros2's base build runs `isaaclab.sh --install`, which iterates
# `source/*` and pip-installs each via `find -exec bash -c '...'`. The find's
# subshells swallow non-zero exits, so a single failing install silently
# leaves a broken state. In practice `source/isaaclab` fails because pip's
# PEP-517 build isolation creates an env without pkg_resources, and the
# package's setup.py imports it. The 4 extension packages
# (isaaclab_assets/mimic/rl/tasks) land but isaaclab itself does not, and
# none of its transitive deps (gymnasium, warp-lang, pin-pink, quadprog, ...)
# get pulled in either.
#
# Fix: install with --no-build-isolation so it uses the host setuptools (which
# has pkg_resources). Backfills both the core package and all its deps.
# -----------------------------------------------------------------------------
RUN ${ISAACLAB_PATH}/isaaclab.sh -p -m pip install --no-cache-dir \
      --no-build-isolation --editable \
      ${ISAACLAB_PATH}/source/isaaclab

# Record the bundled-python path so env.py's "approach B" subprocess detection
# finds it without falling back to its hardcoded candidate list.
RUN echo "${ISAACLAB_PATH}/_isaac_sim/python.sh" > /etc/isaacsim_python_path

# -----------------------------------------------------------------------------
# Build-time sanity check — fails the build if any layer is broken.
# -----------------------------------------------------------------------------
RUN ${ISAACLAB_PATH}/isaaclab.sh -p -c "\
import isaaclab, zmq, msgpack; \
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber; \
print(f'isaaclab OK | zmq={zmq.__version__} | unitree_sdk2py OK')"

WORKDIR ${ISAACLAB_PATH}

# Override the base Isaac Sim image's entrypoint
# (`/bin/sh -c /isaac-sim/runheadless.sh`) so a plain `docker run sim-platform`
# drops into a shell instead of auto-launching Omniverse Kit. IsaacLab's
# docker-compose.yaml already does this via `entrypoint: bash`; we do it in
# the image so it also works for raw `docker run`. Override-able from the CLI:
#   docker run sim-platform python -c "..."
ENTRYPOINT []
CMD ["/bin/bash"]


#TODO: unitree stuff:
#  - At runtime, bind-mount unitree_sim_isaaclab/ so sim_main.py + the dds/,
#    image_server/, action_provider/, layeredcontrol/, tasks/g1_tasks/ modules
#    are usable inside the container.
#    Example:
#      -v $PWD/unitree_sim_isaaclab_for_reference_only:/workspace/unitree_sim_isaaclab:ro
#  - Port unitree_rl_lab's assets/robots/unitree.py (G1-29dof actuator/armature
#    config) for sim-side parity with the real G1.
