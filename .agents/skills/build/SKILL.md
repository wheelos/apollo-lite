---
name: "build"
description: "Apollo-Lite compile workflow. Use when building Apollo modules in the managed dev container or diagnosing a Bazel build failure."
---

# Build and Compile

## When

Use this only for compiling Apollo source and diagnosing compile failures.
For building or publishing WheelOS container images, use the separate
[Container Image Build](../container-build/SKILL.md) skill.

## Prerequisites

- From the repository root, enter the managed development container:

  ```bash
  bash docker/enter_container.sh
  ```

- Run build commands in the container from `/workspace`, as the mapped
  non-root user.
- Preserve the mapped user and shared cache. Never run Bazel as root or hide
  cache-permission problems with a temporary output root.

## Steps

- Use `scripts/bzlmod.py` with explicit Bzlmod consumer modes (`dev`,
  `registry`, `lock-update`, `release`):

  ```bash
  python3 scripts/bzlmod.py dev build --config=product_minimal_sim \
    //products/minimal_sim:minimal_sim
  ```

- Reuse the Bazel repository cache and existing build outputs. Append
  `--config=disk_cache` or `--config=remote_cache --remote_cache=<URL>` when
  configured. Do not clean outputs for ordinary incremental builds.
- Target specific modules or hardware profiles with explicit Bazel labels and
  `--config=` flags (for example `--config=cpu --config=hw_x86_devkit`).
- Tests use `python3 scripts/bzlmod.py dev test ...` (for example
  `//products/minimal_sim:minimal_sim_contract_test`).
- Boundary checks use `python3 scripts/ci/check_l0_boundaries.py --require-repos`.

## Acceptance

- The requested targets build successfully in the intended CPU/GPU mode.
- Required tests pass when behavior changes. Build success alone does not
  establish runtime or release acceptance.
- Verify expected artifacts and report any warnings affecting reuse or delivery.

## Failure handling

- Stop and identify the first actionable error before changing commands or
  source. Do not blindly retry or fix unrelated failures; request approval
  before expanding scope. If Bazel terminates unexpectedly, inspect its log
  and available memory before considering a retry.
- Do not compile Apollo targets outside the managed container.
- Do not hardcode a username or create root-owned Bazel outputs.
- Do not change verified build flags without a validation reason.
- Do not refresh `MODULE.bazel.lock` to recover from a missing module without
  first inspecting the registry error and getting approval for the lockfile
  change.

## Sources (SSOT)

- `scripts/bzlmod.py`
- `docker/enter_container.sh`
- `tools/products/profiles.bazelrc`
- `docs/build-release.md`
