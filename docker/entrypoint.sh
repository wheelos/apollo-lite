#!/usr/bin/env bash
set -euo pipefail

uid="${HOST_UID:?HOST_UID is required}"
gid="${HOST_GID:?HOST_GID is required}"
rm -f /tmp/wheelos-container-initialized
if [[ ! "${uid}" =~ ^[0-9]+$ || ! "${gid}" =~ ^[0-9]+$ || "${uid}" == "0" ]]; then
  echo "HOST_UID and HOST_GID must be numeric, and HOST_UID must be non-root." >&2
  exit 1
fi

if ! getent group "${gid}" >/dev/null; then
  groupadd --gid "${gid}" "wheelos_g${gid}"
fi
if ! getent passwd "${uid}" >/dev/null; then
  useradd --uid "${uid}" --gid "${gid}" --home-dir /home/builder \
    --no-create-home --shell /bin/bash "wheelos_u${uid}"
fi

identity=(setpriv --reuid "${uid}" --regid "${gid}" --clear-groups)
if ! "${identity[@]}" test -w /home/builder; then
  echo "Container HOME is not writable by ${uid}:${gid}." >&2
  exit 1
fi

# Bazel cache mounts live under /home/builder. Docker may create missing
# target parents as root; pre-create and assign them to the invoking UID/GID.
mkdir -p /home/builder/.cache/bazel/repo_cache \
  /home/builder/.cache/bazel/disk_cache
chown -R "${uid}:${gid}" /home/builder/.cache

touch /tmp/wheelos-container-initialized
exec "${identity[@]}" "$@"
