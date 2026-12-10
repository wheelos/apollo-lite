# Shared Cyber system

`//tools/system:runtime` assembles one Core runtime. Its default contains
Core tools and Cyber configuration only; it does not start components. Optional
vehicle, sensor and Roadlog contributions are selected explicitly. It is not a
complete autonomous-driving product or a hardware-qualified deployment.

Build in the managed container using local source overrides:

```bash
python3 scripts/bzlmod.py dev build --config=cpu //tools/system:runtime
source bazel-bin/tools/system/runtime/bin/setup.bash
cyber_monitor
```

The same `bin/setup.bash` is used from the source build or an extracted
archive. Component libraries are in `lib/`; module executables are in
`bin/<module>/`. Building and sourcing never start components. See the
[Core runtime contract](../../pkgs/core/runtime/README.md).

## Optional inputs

| Flag | Meaning |
| --- | --- |
| `--//tools/system:vehicle=true` | Include the vehicle component |
| `--//tools/system:vehicle_config=//assets:canbus_config` | Required vehicle CAN configuration |
| `--//tools/system:vehicle_parameters=//assets:parameters` | Required vehicle parameters |
| `--//tools/system:vehicle_flags=//assets:vehicle_flags` | Required vehicle flags |
| `--//tools/system:sensors=camera\|lidar\|combined` | Include camera, LiDAR or both |
| `--//tools/system:camera_config=//assets:camera_config` | Required for camera |
| `--//tools/system:lidar_config=//assets:lidar_config` | Required for LiDAR |
| `--//tools/system:roadlog=true` | Include Roadlog under `bin/roadlog/` |
| `--//tools/system:cyber_configuration=//assets:cyber_conf` | Replace the shared Core configuration filegroup |

These configuration labels are examples, not shipped deployment inputs.
Missing required module inputs fail during Bazel analysis. Hardware backend
selection and reviewed calibration remain separate requirements. A successful
build does not authorize hardware startup.

## Archive

Use the same selection flags for the runtime and its explicitly declared tar:

```bash
python3 scripts/bzlmod.py dev build --config=cpu //tools/system:runtime_tar
```

This local archive is not production release qualification. Keep recordings
and logs outside the runtime. Playback, physical hardware and vehicle actuation
require an explicitly approved isolated environment and safety procedure.

## System integration fixture

`tools/system/tests` is a standalone Bazel module with a fake CAN backend and
a synthetic image publisher; it does not depend on vehicle-kit or sensor-kit.
Run `//:integration` only in a device-free, IPC-private container with at least
1 GiB shared memory, a private network and a private `/tmp` tmpfs. With the
checkout mounted at `/apollo` and Bazel 8.8.1 available in the container:

```bash
ROOT=/apollo
cd "$ROOT/tools/system/tests"
bazel test --jobs=4 --test_output=errors \
  --override_module=wheelos_core="$ROOT/pkgs/core" \
  --override_module=wheelos_msgs="$ROOT/pkgs/wheelos_msgs" \
  --override_module=wheelos_common="$ROOT/pkgs/common" \
  --override_module=hardware.build="$ROOT/pkgs/hardware/build" \
  --override_module=hardware.vehicle="$ROOT/pkgs/hardware/vehicle" \
  --override_module=hardware.canbus="$ROOT/pkgs/hardware/canbus" \
  --@hardware.build//tools/hardware:canbus=fake \
  --@hardware.build//tools/hardware:vehicle=devkit \
  //:module_test //:model_module_test //:ownership_test \
  //:vehicle_contribution_test //:sensor_contribution_test //:integration
```

Provide registry access or a populated dependency cache. The test exercises
separate launches, a monitor and one recorder against both the source runtime
and a relocated archive, including sensor operation after vehicle shutdown.
It is not a hardware or production release qualification.
