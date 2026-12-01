---
name: openloc-fusion-ablation
description: Validate OpenLoc fusion on existing raw IMU/LiDAR recordings with same-input ODOM/GNSS/map source ablations, explicit diagnostic outcomes, exact local isolation and honest accuracy boundaries.
---

# OpenLoc Fusion Source Ablation

## Scope

Use for an existing-dataset fusion baseline or a measured algorithm change,
not a Cyber throughput or replay-sender benchmark. Validate the native local
algorithm and actual global corrections. Do not substitute external ODOM,
synthetic inputs, unit tests or successful message transport for this task.

Repository knowledge and current results live only in
[`ad_agents/context/`](../../../ad_agents/context/README.md). Read:

- [Current raw-native baseline and historical boundaries](../../../ad_agents/context/modules/localization/knowledge/openloc-three-source-dataset-baseline.md)
- [Integration plan and remaining architecture gaps](../../../ad_agents/context/modules/localization/knowledge/openloc-global-integration-plan.md)
- [Canonical container/build commands](../../../ad_agents/context/framework/build/build-and-test-command-registry.md)

## Prerequisites

1. Read `pkgs/openloc/AGENTS.md`, `README.md`, relevant source/tests and Git
   status. It is an independent Bazel workspace.
2. Use the current user's managed **test** container and mapped non-root
   UID/GID. Reuse existing caches and dependencies; unset `LD_LIBRARY_PATH`.
   Do not select another user's container or install ad hoc packages.
3. Confirm prepared raw inputs declare `external_odometry_used=false`.
   Pin the raw manifest and every referenced file, supplied-map metadata,
   frames/cloud, calibration/extrinsics and GNSS manifest/files. Preserve
   original integer measurement/receive timestamps, point times and sequence.
4. Declare each capture/window, source availability, numeric local config,
   map frame/geographic status, antenna lever arm and initialization policy.
   Missing GNSS is unavailable coverage, not a zero-error result.
5. Capture the selected source/config hashes, optimized ELF and loader-resolved
   DSOs before running; verify them afterward. Keep raw data read-only and
   use a fresh evidence directory. Never overwrite a completed baseline.

## Procedure

### 1. Build the native entry

Use `whl start test` when no managed test container exists. Select the current
user's running container as `CONTAINER`, then run from the Apollo-Lite root:

```bash
docker exec --user "$(id -u):$(id -g)" \
  -w /apollo/pkgs/openloc "$CONTAINER" \
  env -u LD_LIBRARY_PATH bazel build -c opt //:native_lio_replay
```

Do **not** add Apollo root/consumer `--config=dev` to this independent package.
Build success does not establish algorithm correctness.

### 2. Freeze one local configuration per capture

Keep bootstrap voxel, deskew, stationary/motion initialization, extrinsics,
all estimator thresholds and input window identical across that capture's
arms. Run `odom` first, then `gnss`, `map`, `both` where sources exist.
Do not apply a map seed or GNSS pose to local startup/ODOM.

Use the maintained entry from the Apollo-Lite root:

```bash
python3 pkgs/openloc/test/integration/map/run_native_map_diagnostic.py \
  --container "$CONTAINER" \
  --binary pkgs/openloc/bazel-bin/native_lio_replay \
  --input "$RAW_INPUT" --output "$NEW_OUTPUT" \
  --global-owner diagnostic-ci --arm odom \
  --motion-bootstrap --motion-bootstrap-voxel-m "$VOXEL_M"
```

Paths passed through `--container` must be inside the mounted Apollo workspace.
The runner verifies files against their manifests; separately record the raw
manifest hash itself. Use the exact local flags for every subsequent arm,
change `--arm`/output, and add only the applicable source arguments:

| Arm | Additional arguments |
| --- | --- |
| `gnss` | `--gnss-input "$GNSS_INPUT" --gnss-manifest-sha256 "$GNSS_PIN"` |
| `map` | `--map-root "$MAP_ROOT" --map-metadata-sha256 "$MAP_PIN"` plus one map initialization policy below |
| `both` | Both sets of source arguments and one map initialization policy |

Use `--compare-odometry "$ODOM_OUTPUT/replay/odometry.csv"` for each non-ODOM
arm. Use the same explicit `--global-holdback-ns` budget for all global arms;
do not change it after seeing a failure without a separately named experiment.

Choose exactly one map policy:

- **Offline-seeded diagnostic:** `--seed X Y Z QX QY QZ QW` and
  `--seed-description` with provenance/future-information disclosure.
  When a seed epoch is known, supply `--seed-reference-ns` and
  `--seed-maximum-offset-ns` together. This is not autonomous relocalization.
- **Conditional causal acquisition:** `--recovery-policy "$POLICY"` and
  `--recovery-policy-sha256 "$POLICY_PIN"`, without seed arguments.
  Preserve explicit regional/tilt/coverage priors; conditional success is not
  unconstrained whole-map recovery.

Start with receive-ordered deterministic replay without pacing/async workers,
so scheduler variation does not confound the source ablation. Add
`--arrival-paced`, `--async-global`, delayed local LIO or timer output only
as a separately declared scheduling experiment, consistently across its arms.
Different local configurations across captures must be disclosed; they are
not a controlled cross-capture tuning comparison.

### 3. Diagnose before optimizing

Inspect the maintained report's `fusion_diagnostics` and
`metrics.gnss.event_diagnostics`, not just aggregate success/OK counts:

- Every GGA arrival must have a gate/adapter outcome and, when submitted, a
  final owner decision with original source identity and correction revision.
- Distinguish gate rejection, stability wait, adapter rejection, native ODOM
  unavailable, position retained without anchor, owner rejection and actual
  correction. An accepted/retained observation is **not** a fusion update.
- Inspect `fusion_diagnostics.sources`: distinct observations, final
  outcomes/reasons and correction IDs per source. Holdback/pending journal
  entries are not additional accepted measurements.
- Inspect native startup invalid reasons and source-time delay, capability
  degradation, first global initialization, full-pose freshness, map failure
  reasons/rank and explicit findings. Source-time delays are not wall latency.
- `GNSS_GLOBAL_INITIALIZATION_MISSING` is a missing capability, even if
  refusing to invent single-antenna heading is correct. Qualified dual-antenna
  heading and motion-derived heading/alignment are different evidence types.
- Verify source accounting from the original CSVs, not only the JSON counters.
  Preserve unavailable/failed arms as failed coverage; never silently drop them.

### 4. Check isolation and score on common support

Require deterministic ODOM equality against local-only, ignoring **only**
`imu_ms`. Require all local scan decisions/frontiers to agree, ignoring
**only** `processing_ms`, for deterministic source ablations. Investigate a
mismatch before attributing a trajectory difference to fusion quality.

Map/both arms require actual accepted matches, **map-source** correction
commits and initialized global output. A three-source pass additionally needs
GNSS-source correction commits from the same owner. A rejected-only or
unanchored causal arm is not success, even if the runner exits zero.

Compare local/map/both on the same reference epochs and declared timestamp
tolerance. Apply the antenna lever arm and correct coordinate convention;
never compare an IMU-origin pose directly with antenna position. State whether
the scored output revision is predictive or retrospective.
If local needs a display/global transform, use one explicitly declared anchor
and hold it constant; do not fit the complete local trajectory to GNSS.
Show sample counts, per-epoch paired residuals, median/P95/max and equal-scale
XY overlays. Do not claim a benefit when one capture or metric worsens.

GNSS used by fusion or map construction is **consistency**, not independent
truth. Report map/GNSS dependence, receiver accuracy availability, uncalibrated
sigma/covariance and unavailable heading honestly. Never synthesize a heading,
inflate gates, or qualify covariance to force a target-graph result.

### 5. Freeze and report

Retain commands, input/source/runtime pins, raw rejection/decision journals,
full source accounting, isolation checks, JSON summaries and offline HTML.
Verify artifact hashes; record later report-only reanalysis in a new directory
with its reporter hash and original replay hash, not as a new algorithm run.
Include a source-time event view that separates sensor gate decisions, owner
outcomes and actual correction IDs, plus per-arm correction counts, common
support metrics, ODOM isolation and explicit qualification limits. For the
2026-10-24 frozen baseline, regenerate this read-only view from the `pkgs/openloc`
package root with
`python3 .agents/notes/native_fusion_dashboard_20261024_v1/generate_dashboard.py`;
it writes to a separate post-hoc directory and verifies the frozen inputs.

Report separately:

1. Functional native/source fusion behavior and actual correction counts.
2. Initialization, observability and consistency failures still present.
3. Diagnostic CI versus target `FixedLagGlobalAlignment` availability.
4. Independent accuracy, full-route/transition coverage and live 100 Hz
   qualification, each only when independently measured.

Update the existing canonical baseline/plan and nearest context index/catalog
when requested; keep run logs/data under ignored `.agents/notes/`.

## Focused diagnostic regressions

For changes to the Python report or source ledger, use the existing tests in
the same managed package environment after the build:

```bash
env -u LD_LIBRARY_PATH python3 test/integration/map/native_map_diagnostic_test.py \
  bazel-bin/native_lio_replay
env -u LD_LIBRARY_PATH python3 test/integration/map/native_gnss_diagnostic_test.py \
  bazel-bin/native_lio_replay
```

Then apply the report to the frozen real-data outputs or replay changed
algorithm code with the same pinned inputs. Synthetic regressions alone do
not replace real-data fusion validation.

## Failure handling

Stop at the first actionable command/validation failure. Read the canonical
anti-pattern index, expose the original error, identify the owning workspace,
source contract or first mismatching artifact, and follow repository approval
rules before changing execution. Never blindly rerun, switch another user's
container, alter dependencies or relax thresholds to produce success.

## Sources

- `pkgs/openloc/test/integration/map/run_native_map_diagnostic.py`
- `pkgs/openloc/test/integration/map/native_{map,gnss}_diagnostic_test.py`
- `pkgs/openloc/README.md`, `docs/principles.md`, `docs/architecture.md`
- Canonical baseline/plan and command registry linked above.
