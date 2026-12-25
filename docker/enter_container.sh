#!/usr/bin/env bash
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
HOST_UID="$(id -u)"
HOST_GID="$(id -g)"
if [[ "${HOST_UID}" == "0" ]]; then
  echo "Run as the invoking non-root user." >&2
  exit 1
fi

mode="${WHEELOS_MODE:-cpu}"
case "${mode}" in
  cpu) tag="dev-x86_64-22.04-cpu"; gpu=0; default_hw=0 ;;
  test-cpu) tag="test-x86_64-22.04-cpu"; gpu=0; default_hw=0 ;;
  hw-media) tag="dev-x86_64-22.04-hw-media"; gpu=0; default_hw=1 ;;
  algo-gpu) tag="dev-x86_64-22.04-gpu"; gpu=1; default_hw=1 ;;
  orin) tag="dev-orin-jp6.2.1"; gpu=1; default_hw=1 ;;
  *)
    echo "WHEELOS_MODE must be one of: cpu, test-cpu, hw-media, algo-gpu, orin." >&2
    exit 2
    ;;
esac

case "${WHEELOS_HW:-${default_hw}}" in
  true|1) WHEELOS_HW_ENABLED=1 ;;
  false|0) WHEELOS_HW_ENABLED=0 ;;
  *) echo "WHEELOS_HW must be true, false, 1, or 0." >&2; exit 2 ;;
esac

geoloc="${GEOLOC:-cn}"
case "${geoloc}" in
  cn) default_repo="registry.cn-hangzhou.aliyuncs.com/wheelos/apollo-lite" ;;
  us) default_repo="wheelos/apollo-lite" ;;
  *) echo "GEOLOC must be cn or us." >&2; exit 2 ;;
esac

find_free_port() {
  local base="$1"
  python3 - "$base" <<'PY'
import socket, sys
start = int(sys.argv[1])
for port in range(start, 65535):
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        try:
            s.bind(("127.0.0.1", port))
            print(port)
            sys.exit(0)
        except OSError:
            continue
sys.exit(1)
PY
}

image_repo="${WHEELOS_IMAGE_REPO:-${default_repo}}"
WHEELOS_IMAGE="${WHEELOS_IMAGE:-${image_repo}:${tag}}"
WHEELOS_CACHE_DIR="${WHEELOS_CACHE_DIR:-${XDG_CACHE_HOME:-${HOME}/.cache}/wheelos-apollo-lite}"
if [[ "${WHEELOS_CACHE_DIR}" != /* ]]; then
  echo "WHEELOS_CACHE_DIR must be an absolute path." >&2
  exit 2
fi
project_hash="$(printf '%s' "${root}" | sha256sum | cut -c1-12)"
WHEELOS_ROOT="${root}"
WHEELOS_HOME_DIR="${WHEELOS_CACHE_DIR}/homes/${project_hash}/${mode}"
default_port=$((8888 + (HOST_UID % 1000) + ${WHL_PORT_OFFSET:-0}))
WHEELOS_DREAMVIEW_PORT="${DREAMVIEW_PORT:-${default_port}}"
export HOST_UID HOST_GID WHEELOS_IMAGE WHEELOS_CACHE_DIR WHEELOS_ROOT WHEELOS_HOME_DIR WHEELOS_HW_ENABLED WHEELOS_DREAMVIEW_PORT

compose=(
  docker compose
  --project-name "wheelos-apollo-${HOST_UID}-${project_hash}-${mode}"
  -f "${root}/docker/docker-compose.yml"
)
if [[ "${WHEELOS_HW_ENABLED}" == "1" ]]; then
  compose+=(-f "${root}/docker/docker-compose.hw.yml")
  [[ -S /tmp/argus_socket ]] && compose+=(-f "${root}/docker/docker-compose.argus.yml")
else
  compose+=(-f "${root}/docker/docker-compose.ports.yml")
fi
if [[ "${gpu}" == "1" ]]; then
  if ! command -v nvidia-smi >/dev/null || ! nvidia-smi -L >/dev/null 2>&1; then
    echo "GPU mode requested but no NVIDIA GPU is available." >&2
    exit 1
  fi
  if ! docker info --format '{{json .Runtimes}}' | grep -q '"nvidia"'; then
    echo "GPU mode requested but NVIDIA Docker runtime is unavailable." >&2
    exit 1
  fi
  compose+=(-f "${root}/docker/docker-compose.gpu.yml")
fi

container_id="$("${compose[@]}" ps --all -q dev)"
if [[ -z "${container_id}" ]]; then
  if ! docker image inspect "${WHEELOS_IMAGE}" >/dev/null 2>&1; then
    echo "Image not available locally: ${WHEELOS_IMAGE}" >&2
    echo "Build it with: GEOLOC=${geoloc} bash docker/build/build_docker.sh ${mode}" >&2
    exit 1
  fi
  if [[ "${WHEELOS_HW_ENABLED}" == "0" ]]; then
    WHEELOS_DREAMVIEW_PORT="$(find_free_port "${WHEELOS_DREAMVIEW_PORT}")"
    export WHEELOS_DREAMVIEW_PORT
    echo "Dreamview port mapped to http://localhost:${WHEELOS_DREAMVIEW_PORT}"
  fi
  mkdir -p "${WHEELOS_HOME_DIR}" "${WHEELOS_CACHE_DIR}"/{repository,disk}
  "${compose[@]}" up -d --wait --no-recreate --no-build --pull never dev
else
  existing_image="$(docker inspect --format '{{.Config.Image}}' "${container_id}")"
  if [[ "${existing_image}" != "${WHEELOS_IMAGE}" ]]; then
    echo "Existing container uses ${existing_image}, not ${WHEELOS_IMAGE}; remove it explicitly before switching." >&2
    exit 1
  fi
  existing_cache="$(docker inspect --format '{{ index .Config.Labels "io.wheelos.apollo.cache" }}' "${container_id}")"
  if [[ "${existing_cache}" != "${WHEELOS_CACHE_DIR}" ]]; then
    echo "Existing container uses a different cache root; remove it explicitly before switching." >&2
    exit 1
  fi
  existing_gid="$(docker inspect --format '{{ index .Config.Labels "io.wheelos.apollo.gid" }}' "${container_id}")"
  if [[ "${existing_gid}" != "${HOST_GID}" ]]; then
    echo "Existing container uses a different GID; remove it explicitly before switching." >&2
    exit 1
  fi
  existing_hw="$(docker inspect --format '{{ index .Config.Labels "io.wheelos.apollo.hw" }}' "${container_id}")"
  if [[ "${existing_hw}" != "${WHEELOS_HW_ENABLED}" ]]; then
    echo "Existing container uses different WHEELOS_HW setting (${existing_hw} vs ${WHEELOS_HW_ENABLED}); remove it explicitly before switching." >&2
    exit 1
  fi
  if [[ "$(docker inspect --format '{{.State.Running}}' "${container_id}")" != "true" ]]; then
    docker start "${container_id}" >/dev/null
  fi
  for ((attempt = 0; attempt < 30; attempt++)); do
    state="$(docker inspect --format '{{.State.Status}} {{if .State.Health}}{{.State.Health.Status}}{{else}}no-healthcheck{{end}}' "${container_id}")"
    case "${state}" in
      "running healthy") break ;;
      "running starting") sleep 1 ;;
      *) echo "Container is not healthy: ${state}" >&2; exit 1 ;;
    esac
  done
  [[ "${state}" == "running healthy" ]] || { echo "Container did not become healthy." >&2; exit 1; }
fi

exec_args=()
[[ -t 0 ]] || exec_args=(-T)
exec "${compose[@]}" exec "${exec_args[@]}" --user "${HOST_UID}:${HOST_GID}" dev /bin/bash "$@"
