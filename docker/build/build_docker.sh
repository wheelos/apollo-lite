#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
repo_root="$(cd "${script_dir}/../.." && pwd -P)"
target=""
dry=0
check=0
push=0
no_cache=0

usage() {
  cat <<'USAGE'
Usage: build_docker.sh <cpu|test-cpu|runtime-cpu|hw-media|algo-gpu|orin> [options]

Options:
  -g, --geo <cn|us>  Select mirror & registry (cn: Aliyun/TUNA, us: Docker Hub/Ubuntu)
  --check            Validate Dockerfile without exporting an image
  --dry              Print resolved Buildx Bake config
  --no-cache         Disable BuildKit cache
  --push             Push image (requires RELEASE_VERSION env var)
  -h, --help         Show help
USAGE
}

while (($#)); do
  case "$1" in
    cpu|test-cpu|runtime-cpu|hw-media|algo-gpu|orin) target="$1" ;;
    -g|--geo) shift; [[ $# -gt 0 ]] || { echo "Missing value for --geo" >&2; exit 2; }; export GEOLOC="$1" ;;
    --check) check=1 ;;
    --dry) dry=1 ;;
    --no-cache) no_cache=1 ;;
    --push) push=1 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown argument: $1" >&2; usage >&2; exit 2 ;;
  esac
  shift
done

[[ -n "${target}" ]] || { usage >&2; exit 2; }
if ((push)) && [[ -z "${RELEASE_VERSION:-}" ]]; then
  echo "--push requires RELEASE_VERSION." >&2
  exit 2
fi

bake=(docker buildx bake -f "${script_dir}/docker-bake.hcl")
((dry)) && bake+=(--print)
((check)) && bake+=(--check)
((no_cache)) && bake+=(--no-cache)
((push)) && bake+=(--set "${target}.output=type=image,push=true")

cd "${repo_root}"
exec "${bake[@]}" "${target}"
