# WheelOS Apollo-Lite containers

Clean multi-stage containers aligned with `pkgs/core/docker/`. All third-party
C++ dependencies are managed by Bzlmod; images only preinstall the build
toolchain, runtime `.so` libraries, and host-bound SDKs.

## Targets

| Target | Image tag (`registry.cn-hangzhou.aliyuncs.com/wheelos/apollo-lite:*`) | Contents |
| --- | --- | --- |
| `cpu` | `dev-x86_64-22.04-cpu` | Ubuntu 22.04, GCC, Bazel 8.8.1, `patchelf`, `pkg-config`, `libpcap-dev`, `libssl-dev` |
| `test-cpu` | `test-x86_64-22.04-cpu` | `cpu` + `git`, `valgrind`, `clang-format-14`, `shellcheck`, `buildifier 7.1.2`, `black`/`flake8`/`isort` |
| `runtime-cpu` | `runtime-x86_64-22.04-cpu` | Minimal runtime `.so` and Python 3 (no compiler, no Bazel) |
| `hw-media` | `dev-x86_64-22.04-hw-media` | `cpu` + apt FFmpeg (`libav*`) + GStreamer 1.0 SDK |
| `algo-gpu` | `dev-x86_64-22.04-gpu` | CUDA 12.8.1 + TensorRT 10.9 + LibTorch (`/usr/local/libtorch`) + `coinor-libipopt-dev` + FFmpeg/GStreamer |
| `orin` | `dev-orin-jp6.2.1` (`linux/arm64`) | L4T TensorRT + cuDNN 9 + apt FFmpeg/GStreamer + pinned Orin LibTorch (`LOCAL_HTTP_ADDR`) |

## Build

```bash
bash docker/build/build_docker.sh cpu
bash docker/build/build_docker.sh test-cpu
bash docker/build/build_docker.sh runtime-cpu
bash docker/build/build_docker.sh hw-media
bash docker/build/build_docker.sh algo-gpu
LOCAL_HTTP_ADDR=http://<cache> bash docker/build/build_docker.sh orin
```

Pass `-g cn|us` to switch Ubuntu apt mirrors and image registry (`cn`: Aliyun/TUNA,
`us`: Docker Hub/Ubuntu), `--check` to validate the Dockerfile, `--dry` to print
Bake config, or `RELEASE_VERSION=<ver> ... --push` for versioned releases.
Set `CACHE_REGISTRY` to enable BuildKit registry caching.

## Enter (isolated from legacy containers)

```bash
bash docker/enter_container.sh                        # cpu (bridge + dynamic Dreamview port)
WHEELOS_HW=true bash docker/enter_container.sh        # cpu + host net, privileged, /dev, X11
WHEELOS_MODE=test-cpu bash docker/enter_container.sh
WHEELOS_MODE=hw-media bash docker/enter_container.sh  # default WHEELOS_HW=true
WHEELOS_MODE=algo-gpu bash docker/enter_container.sh  # default WHEELOS_HW=true + NVIDIA GPU
WHEELOS_MODE=orin bash docker/enter_container.sh      # default WHEELOS_HW=true + NVIDIA GPU
```

`GEOLOC=cn|us` selects the matching image registry; `DREAMVIEW_PORT` or
`WHL_PORT_OFFSET` controls multi-user bridge port mapping (`WHEELOS_HW=false`).
Containers run strictly as the invoking non-root UID/GID with private IPC and
isolated caches under `${XDG_CACHE_HOME:-$HOME/.cache}/wheelos-apollo-lite`.
They never share state, tags, or caches with legacy `apollo_dev_*` containers.
