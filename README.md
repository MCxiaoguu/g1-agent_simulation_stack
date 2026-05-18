# simulation-platform
Simulation Platform for agent, VLA, and nav development

## Docker (ROS2 build)
KEY: use v2.1.1 branch for isaaclab
All commands below are run from inside the `IsaacLab/` subdirectory unless noted.

### Build the ROS2 image

The `container.py` helper wraps `docker compose` and selects a profile defined in `docker/docker-compose.yaml`.
To build the ROS2 Humble variant (`docker/Dockerfile.ros2`, layered on top of `isaac-lab-base`):

```bash
# From IsaacLab/
python docker/container.py build ros2
```

The first run prompts about X11 forwarding and persists the answer to `docker/.container.cfg`. On a
headless / SSH host with no `DISPLAY`, answer `N` (or set `x11_forwarding_enabled = 0` in
`docker/.container.cfg`) — otherwise the build trips on `KeyError: 'DISPLAY'` inside
`docker/utils/x11_utils.py`.

Other useful subcommands (all take the same `ros2` profile arg):

```bash
python docker/container.py start ros2   # build + create container in detached mode
python docker/container.py enter ros2   # open a bash shell inside the running container
python docker/container.py stop  ros2   # stop and remove the container
python docker/container.py build ros2 --info   # print resolved docker-compose config
```

### Manual `docker run` (debugging)

The command below mirrors what `container.py start ros2` does (host networking, all GPUs, Isaac Sim
cache volumes, source bind-mounts, `bash` entrypoint) and additionally bind-mounts the host
`simulation-platform/` directory at `/workareas` inside the container so you can iterate on
sibling repos without rebuilding the image.

```bash
docker run -it --rm \
  --name isaac-lab-ros2-debug \
  --network host \
  --gpus all \
  --entrypoint bash \
  -e ACCEPT_EULA=Y \
  -e OMNI_KIT_ALLOW_ROOT=1 \
  -e ISAACSIM_PATH=/workspace/isaaclab/_isaac_sim \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/root/.ros/fastdds.xml \
  -e CYCLONEDDS_URI=/root/.ros/cyclonedds.xml \
  -v "$HOME/simulation-platform":/workareas \
  -v "$PWD/source":/workspace/isaaclab/source \
  -v "$PWD/scripts":/workspace/isaaclab/scripts \
  -v "$PWD/docs":/workspace/isaaclab/docs \
  -v "$PWD/tools":/workspace/isaaclab/tools \
  -v isaac-cache-kit:/isaac-sim/kit/cache \
  -v isaac-cache-ov:/root/.cache/ov \
  -v isaac-cache-pip:/root/.cache/pip \
  -v isaac-cache-gl:/root/.cache/nvidia/GLCache \
  -v isaac-cache-compute:/root/.nv/ComputeCache \
  -v isaac-logs:/root/.nvidia-omniverse/logs \
  -v isaac-carb-logs:/isaac-sim/kit/logs/Kit/Isaac-Sim \
  -v isaac-data:/root/.local/share/ov/data \
  -v isaac-docs:/root/Documents \
  -v isaac-lab-docs:/workspace/isaaclab/docs/_build \
  -v isaac-lab-logs:/workspace/isaaclab/logs \
  -v isaac-lab-data:/workspace/isaaclab/data_storage \
  isaac-lab-ros2
```

Notes:

- Run this from `simulation-platform/IsaacLab` so the `$PWD/...` bind mounts resolve.
- Requires the [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html) for `--gpus all`.
- `--network host` is required to match the compose setup (used for ROS2 DDS discovery and Isaac Sim streaming).
- The named volumes (`isaac-cache-*`, `isaac-*`, `isaac-lab-*`) are created by Docker on first use; they preserve Isaac Sim shader/pip caches across runs. Drop those lines for a truly throwaway run.
- For a GUI-enabled run, add `-e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix -v "$XAUTHORITY:/root/.Xauthority:ro"` (only meaningful when `DISPLAY` is set).


  docker run -it --rm \
    --name sim-platform-debug \
    --network host \
    --gpus all \
    -e ACCEPT_EULA=Y \
    -e OMNI_KIT_ALLOW_ROOT=1 \
    -v "$PWD":/workareas/simulation-platform \
    -w /workareas/simulation-platform \
    sim-platform

to use specific gpu:   docker run -it --rm \
    --name sim-platform-debug \
    --network host \
    --gpus '"device=0"' \
    -e ACCEPT_EULA=Y \
    -e OMNI_KIT_ALLOW_ROOT=1 \
    -v "$PWD":/workareas/simulation-platform \
    -w /workareas/simulation-platform \
    sim-platform

changed default bash entrypoint from running /isaac-sim/runheadless.sh to /bin/bash (nothing run automatically)