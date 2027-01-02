# Host setup and container lifecycle

Use the managed development container for repository builds, tests and lint.
The host scripts prepare Docker and system integration; they do not start the
autonomous-driving runtime.

## Prerequisites

- Ubuntu 22.04 host;
- Docker with the NVIDIA Container Toolkit for GPU work;
- at least 8 CPU cores and 8 GB RAM recommended;
- an NVIDIA Turing or newer GPU when selecting the GPU development image.

## Prepare the host

The recommended interactive setup installs Docker, the NVIDIA container
toolkit and optional system integrations:

```bash
sudo bash docker/setup_host/setup_host.sh
```

For unattended runs that accept conservative defaults:

```bash
sudo bash docker/setup_host/setup_host.sh < /dev/null
```

Review [`config_system.sh`](../docker/setup_host/config_system.sh) before using
the fully automated `yes` pipeline. Optional udev, CAN, clock, jetson, headless
and boot-service changes affect the host outside this repository.

After successful setup, the readiness marker is:

```text
/etc/wheelos_setup_host.done
```

## Container lifecycle

`docker/enter_container.sh` is the single container entrypoint (replacing the
removed multi-file `docker/scripts/whl.sh` wrapper). It selects modes via
`WHEELOS_MODE` (`cpu`, `test-cpu`, `hw-media`, `algo-gpu`, `orin`), maps the
invoking non-root user UID/GID, and isolates project names per user and repo:

```bash
bash docker/enter_container.sh start
bash docker/enter_container.sh enter            # default when subcommand is omitted
bash docker/enter_container.sh exec -- python3 --version
bash docker/enter_container.sh status
bash docker/enter_container.sh stop
bash docker/enter_container.sh rm
bash docker/enter_container.sh pull             # pull image; recreate with rm + start
bash docker/enter_container.sh help
```

Useful environment overrides:

- `WHEELOS_MODE`: `cpu` (default), `test-cpu`, `hw-media`, `algo-gpu`, `orin`;
- `WHEELOS_HW`: `0`/`1`/`true`/`false` (overrides mode default);
- `WHEELOS_IMAGE`: custom image override;
- `WHEELOS_CACHE_DIR`: absolute host cache root (default:
  `${XDG_CACHE_HOME:-$HOME/.cache}/wheelos-apollo-lite`);
- `WHEELOS_WORKSPACE_ROOT`: peer product checkout mounted at `/workspace`.
  It defaults to the Apollo-Lite repository. Set it to the Agro or another
  product repository root to run that product in the shared WheelOS container.
- `GEOLOC`: `cn` (default) or `us`;
- `WHL_PORT_OFFSET`: optional offset added to the Dreamview port.

Useful semantics:

- `start` uses an already available local image and waits for initialization;
- `enter` starts the container when needed and opens a shell;
- `stop` preserves the container;
- `rm` removes the container and its Compose network while preserving
  bind-mounted host data;
- `pull` pulls the configured image without replacing a running container.

## Optional host-local Bazel remote cache

On the Docker host, start the shared cache separately from the container helper:

```bash
bash scripts/start_bazel_remote.sh
docker logs --tail 20 bazel-remote
```

The script publishes HTTP only on `127.0.0.1:19090`, stores cache data under
the invoking user's `~/.cache/bazel-remote`, and limits it to 5 GiB by default.
Use a dedicated directory, not Bazel's existing repository or disk cache
directory. Run `bash scripts/start_bazel_remote.sh --help` for overrides.
Docker may pull the pinned image if it is not already available. An existing
container with the same name is never replaced; use `docker start bazel-remote`
to restart a stopped container after inspecting it.

The loopback service has no authentication: all local users able to reach it
can read and write cached artifacts. Use it only with mutually trusted users.
Containers on the same Docker network may also reach its internal HTTP port.
The dev container uses host networking; the test container does not, so its
`127.0.0.1` does not reach this service. Repository and local disk caches
remain separate. Configure clients separately and verify their effective
settings with `--announce_rc`.

## System services

Host systemd units (if installed by `setup_host`) manage container startup and
optional UI services. Service start does not establish autonomous-driving
readiness.

Inspect service state with:

```bash
systemctl status whl-container.service
systemctl status whl-dreamview.service
```

## Next steps

After entering the development container:

```bash
python3 scripts/bzlmod.py dev test --config=product_minimal_sim \
  //products/minimal_sim:minimal_sim_contract_test
python3 scripts/bzlmod.py dev build --config=product_minimal_sim \
  //products/minimal_sim:minimal_sim
```

See the [build, release, and extension guide](build-release.md), the
[runtime product contract](../pkgs/core/runtime/README.md), and the
[documentation map](README.md) for runtime build and setup guidance.
