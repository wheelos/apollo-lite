# Build, Release, Secondary Development, and Cyber Tools

Apollo-Lite is a **general low-speed and open-space autonomous-driving
product repository**: it combines WheelOS Core, hardware abstractions,
toolchain capabilities, and general-purpose algorithms/scenarios. `agro` is
another product repository at the same product layer, focused on agricultural
scenarios. Both repositories consume the WheelOS foundation and share the
same Bzlmod/runtime/configuration contracts.

## Design Principles (The Zen of WheelOS)

1. **Foundation and products are separate layers.** Core and hardware manage
   resources and device abstraction. Apollo-Lite and Agro are peer products
   that integrate algorithms and scenarios at the product layer.
2. **Explicit dependencies only.** Release builds resolve immutable versions
   from a Bzlmod registry; local checkouts require `--config=dev` and never
   enter `MODULE.bazel`.
3. **One entrypoint per job.** Container: `docker/enter_container.sh`. Build:
   `scripts/bzlmod.py` + Bazel `--config=`. Runtime: `bin/setup.bash`.
4. **Relocatable by default.** Runtimes resolve relative paths from
   `WHEELOS_RUNTIME_ROOT`; no hardcoded `/apollo/` or host paths in artifacts.
5. **Replace and compose, do not fork.** Extend chassis via factory registries,
   override configs by exact destination path, and assemble products with
   `runtime_module`.
6. **Separate code from data.** Keep logs, recordings, large maps, and
   models/engines outside the runtime tree.
7. **Minimal closed loop first.** Keep `minimal_sim` testable, packagable, and
   runnable as the baseline.
8. **Safe defaults, explicit authorization.** Installation and `source` never
   start components; road, HIL, and actuation runs require calibration and
   approval.
9. **Visible debt, enforceable boundaries.** Track temporary transitive
   dependencies and version drift with CI gates.
10. **Delete dead layers.** Prefer removal over keeping unused wrappers or
    aliases.

## Three-Layer Reference Architecture

WheelOS is organized as three replaceable layers:

```text
Scenario / Peer Product Entry
  Industrial transport | field/agricultural vehicles | mobile robots
  ↓ validated product composition
WheelOS Autonomy SDK
  Perception | Localization | Planning | Control
  ↓ replaceable components
WheelOS Core
  Runtime | zero-copy | hardware abstraction | build/deploy |
  time/data | diagnostics
```

### 1. Scenario / Customer Entry

This layer owns application scenarios, product composition, peer-product
configuration, vehicle/implement parameters, maps, models, calibration, and
product acceptance. Apollo-Lite is a general autonomous-driving product.
`agro` is another peer product for agriculture. It may reuse SDK components
and hardware drivers, but neither product is a copy or wrapper of the other.

### 2. WheelOS Autonomy SDK

This layer owns replaceable algorithms and their interfaces:

- **Perception:** sensor fusion, detection, segmentation, and diagnostics.
- **Localization:** IMU/wheel/GNSS/scan/SDMap alignment and ODOM ownership.
- **Planning:** routes, trajectories, mission and scenario policies.
- **Control:** vehicle and robot control, actuator mapping, and safety gating.

Algorithms remain in capability repositories and expose `runtime_module`
targets. Products select only the required modules and apply configuration,
assets, calibration, and launch topology.

### 3. WheelOS Core

This layer owns infrastructure shared by every product:

- Cyber Runtime and `mainboard` process lifecycle.
- Message transport, zero-copy/shared-memory paths, time and clock ownership.
- Hardware abstraction and independent driver SDK modules.
- Bzlmod/Bazel build and runtime-product assembly.
- `bin/setup.bash`, relocation, diagnostics, logging, recording, and packaging.

The invariant is that infrastructure never owns a scenario policy, and a
product never forks Core or hardware merely to customize an algorithm.

## Apollo-Lite and Scenario Products

Apollo-Lite and [`agro`](https://github.com/wheelos/agro) are peer product
repositories, not an upstream/downstream pair. Both integrate general
WheelOS capabilities and may add their own algorithms and scene packages:

| Contract | Apollo-Lite | Peer Product |
| --- | --- | --- |
| Dependencies | General Apollo-Lite modules, hardware, and toolchain | Agricultural platform, implement, hardware, algorithms, and assets |
| Runtime | Own `runtime_product` and `runtime_archive` | Own `runtime_product`, launch topology, and contract tests |
| Configuration | General platform and low-speed defaults | Agricultural platform/implement overrides and calibration |
| Delivery | Locked general-product tarballs | Locked Agro tarballs, provenance, and target-device validation |

Do not place agricultural or scenario-specific algorithms, scenes, implements,
or maps in Apollo-Lite. Do not copy shared runtime/configuration logic into
`agro`; consume the same `runtime_module` and `runtime_product` mechanisms.

### Enter a peer product repository with the shared WheelOS container

```bash
cd /path/to/agro
WHEELOS_WORKSPACE_ROOT="$PWD" \\
  bash /path/to/apollo-lite/docker/enter_container.sh

# Inside the container
cd /workspace
python3 scripts/bzlmod.py dev test --config=product_minimal_sim \\
  //products/minimal_sim:minimal_sim_contract_test
python3 scripts/bzlmod.py dev build --config=product_minimal_sim \\
  //products/minimal_sim:minimal_sim_tar
```

---

## 1. Build and Run

### Prerequisites

- Ubuntu 22.04 host with Docker (see [host setup](setup.md)).
- Bazel `8.8.1` (pinned in `.bazelversion`) and Python 3.10+ (provided inside
  the managed development container).
- SSH access to repositories in [`wheelos.repos`](../wheelos.repos) when
  building in `dev` mode.

### Enter the development container

```bash
bash docker/enter_container.sh
```

`docker/enter_container.sh` maps the invoking non-root user UID/GID and
supports `enter` (default), `start`, `exec -- <cmd...>`, `stop`, `rm`,
`status`, `pull`, and `help`. Set `WHEELOS_MODE` to `cpu` (default),
`test-cpu`, `hw-media`, `algo-gpu`, or `orin`.

### Fetch local development checkouts (`dev` mode only)

```bash
mkdir -p pkgs
vcs import pkgs < wheelos.repos
python3 -m unittest discover -s scripts/ci/tests -p test_l0_boundaries.py -v
python3 scripts/ci/check_l0_boundaries.py --require-repos
```

### Build and test

Use [`scripts/bzlmod.py`](../scripts/bzlmod.py) as the single isolated build
entrypoint (`dev`, `registry`, `lock-update`, `release`, `snapshot`):

```bash
# Minimal closed-loop simulation baseline (contract test + runtime + tarball)
python3 scripts/bzlmod.py dev test --config=product_minimal_sim \
  //products/minimal_sim:minimal_sim_contract_test
python3 scripts/bzlmod.py dev build --config=product_minimal_sim \
  //products/minimal_sim:minimal_sim \
  //products/minimal_sim:minimal_sim_tar

# Hardware runtime example (camera modules require WHEELOS_MODE=hw-media)
python3 scripts/bzlmod.py dev build --config=cpu --config=hw_x86_devkit \
  //tools/hardware:runtime

# Shared Core system assembly (tools-only by default; opt in to vehicle/sensors/roadlog)
python3 scripts/bzlmod.py dev build --config=cpu --config=opt \
  //tools/system:runtime
```

Caching options:

- `--config=disk_cache` — local disk cache (`~/.cache/bazel-disk-cache`).
- `--config=remote_cache --remote_cache=https://cache.example.com` — read-only
  remote cache (use `--config=remote_cache_write` only in trusted CI).
- Note: `dev` reads `.bazelrc.user`; isolated `registry` and `release` modes
  ignore `.bazelrc.user` and require explicit cache flags.

### Activate and run

Every build output and extracted tarball shares the same relocatable layout
(`bin/`, `lib/`, `conf/`, `dag/`, `launch/`, `assets/`), activated solely by
`bin/setup.bash`:

```bash
source bazel-bin/products/minimal_sim/minimal_sim/bin/setup.bash
cyber_launch start launch/minimal_sim/minimal_sim.launch
```

In a second terminal (also after sourcing `bin/setup.bash`), verify the
expected 7-process closed-loop topology (`static_transform`,
`rtk_localization`, `collision_guardian`, `monitor`, `guardian`, `control`,
`simulation`):

```bash
cyber_diag --topology
cyber_node list
cyber_channel list
cyber_channel hz /apollo/sensor/gnss/odometry
cyber_monitor
```

Stop the launch cleanly with:

```bash
cyber_launch stop launch/minimal_sim/minimal_sim.launch
```

To debug a single DAG instead of the full launch (do not run duplicates):

```bash
mainboard -d dag/monitor/monitor.dag
```

### Core semantic contracts

Keep these invariants explicit across every module and product config:

- **Time basis:** `products/minimal_sim/conf/global_flagfile.txt` sets
  `--use_sim_time=true` and `--use_cyber_time=true` (pair replay with
  `cyber_recorder play -f <file> --clock`). Never copy simulation-time flags to
  live hardware.
- **Units:** SI throughout (`m`, `m/s`, `rad`, `rad/s`, `s`), as shown in
  `products/minimal_sim/conf/simulation.conf` (`--sim_physics_dt=0.002`,
  `--sim_control_dt=0.01`, `--sim_init_speed_mps`, `--sim_init_yaw_rate_radps`).
- **Frames:** publish static extrinsics through `static_transform` and keep
  frame chains explicit (`world`/`map` → `odom` → `base_link` → sensor frames).
- **Safe defaults:** `minimal_sim_contract_test.py` enforces
  `--sim_receive_guardian=true`, `--monitor_enable_safety_in_sim=true`,
  `require_initial_system_status: true`, and `estop_latch_enable: true`, and
  rejects embedded `.record`, `.onnx`, `.engine`, `.trt`, or `.log` files.

Verified `minimal_sim` channel contracts (from
`pkgs/simulation/modules/simulation/README.md` and
`pkgs/localization/modules/rtk_localization/conf/rtk_localization.pb.txt`):

| Channel | Direction | Units / Convention |
| --- | --- | --- |
| `/apollo/control` | Control/Guardian → Simulation | Throttle/brake `[0, 100]%`, steering `[-100, 100]%` |
| `/apollo/canbus/chassis` | Simulation → Control/Monitor | Speed in `m/s`, SI geometry |
| `/apollo/canbus/chassis_detail` | Simulation → Diagnostics | Detailed chassis feedback |
| `/apollo/sensor/gnss/odometry` | Simulation → RTK Localization | Rear-axle pose/odometry |
| `/apollo/localization/pose` | RTK Localization → Control | VRF acceleration: `x=right`, `y=forward` |
| `/apollo/localization/msf_status` | RTK Localization → Monitor | Localization health/status |

Run the automated preflight gate before launching any runtime tree:

```bash
python3 scripts/preflight.py --runtime bazel-bin/products/minimal_sim/minimal_sim
# Add --checksums /path/to/SHA256SUMS for external calibration/map/model files
# Add --live to include 'cyber_diag --topology --json'
```

---

## 2. Release, Binary Installation, and Testing

### Release workflow

1. Publish all required module versions to the Bzlmod registry (for example
   `https://bcr.wheelos.cn/`).
2. Update and commit `MODULE.bazel.lock`:

   ```bash
   python3 scripts/bzlmod.py lock-update build --config=product_minimal_sim \
     //products/minimal_sim:minimal_sim_tar
   ```

3. Validate in isolated `release` mode (ignores `.bazelrc.user` and `--config=dev`):

   ```bash
   python3 scripts/bzlmod.py release test --config=product_minimal_sim \
     //products/minimal_sim:minimal_sim_contract_test
   python3 scripts/bzlmod.py release build --config=product_minimal_sim \
     //products/minimal_sim:minimal_sim_tar
   ```

4. Push a `v*` tag to trigger [`.github/workflows/release.yml`](../.github/workflows/release.yml),
   which outputs:
   - `minimal_sim-<tag>-<profile>.tar.gz`
   - `minimal_sim-<tag>-<profile>.tar.gz.sha256`
   - `snapshot.json`

ARM64 / Jetson Orin: use native Orin builds (`target_profile: orin_native`),
not a generic cross-compile option. Validate the target device's JetPack/L4T,
system libraries, CUDA/NVMM, sensor devices, and runtime ABI before release.

### Binary installation (relocatable tarball)

Installation never starts components and never requires Bazel on the target:

```bash
# 1. Verify integrity and inspect archive layout
sha256sum -c minimal_sim-<tag>-linux_amd64.tar.gz.sha256
tar -tzf minimal_sim-<tag>-linux_amd64.tar.gz | head

# 2. Extract to a writable target directory
sudo mkdir -p /opt/wheelos/minimal_sim
sudo tar -xzf minimal_sim-<tag>-linux_amd64.tar.gz -C /opt/wheelos/minimal_sim

# 3. Activate and run
source /opt/wheelos/minimal_sim/bin/setup.bash
cyber_diag
cyber_launch start launch/minimal_sim/minimal_sim.launch
```

For Core tools only (no product modules), `wheelos_core` also provides a Debian
package target (`bazel build --config=release //:core_deb`, installing under
`/opt/wheelos/core`).

### End-to-end testing ladder

Test progressively from lowest to highest risk:

| Stage | Goal | Command / Tools |
| --- | --- | --- |
| 1. Boundary & lint | Enforce repo architecture, no `modules/`, no `/apollo/` paths | `python3 -m unittest discover -s scripts/ci/tests -p test_l0_boundaries.py -v && python3 scripts/ci/check_l0_boundaries.py --require-repos` |
| 2. Minimal simulation | Verify 7-process closed-loop contract & runtime packaging | `python3 scripts/bzlmod.py dev test --config=product_minimal_sim //products/minimal_sim:minimal_sim_contract_test` |
| 3. Hardware bench | Validate one sensor/chassis DAG at a time | `//tools/hardware:runtime` + `mainboard -d dag/<mod>/<mod>.dag`, plus `pkgs/hardware/*/tools/` |
| 4. Record & replay | Freeze field/sim data as regression inputs | `cyber_recorder record` / `play --clock`, `pkgs/tool_kit/modules/tools/whl-debug/` |
| 5. Pre-vehicle gate | Verify safe defaults, calibration, and isolation | Confirm `COMPLETE_MANUAL`, E-stop/watchdog, Cyber domain ID, reviewed extrinsics, and explicit authorization |

Keep recordings and logs outside the runtime directory (for example `/tmp/` or a
dedicated data partition via `GLOG_log_dir`).

---

## 3. Secondary Development

Create a peer product repository modeled after `agro`, consuming WheelOS
through Bzlmod. It may reuse general Apollo-Lite algorithms and add its own
scene-specific algorithms/configuration; do not copy Apollo-Lite wholesale
without a distinct product responsibility.

### Add a new algorithm module

A complete, runnable starter product is included at
[`products/hello_module/`](../products/hello_module/README.md). Copy it into
your peer product repository to start quickly:

```bash
python3 scripts/bzlmod.py dev test --config=cpu --config=opt \
  //products/hello_module:hello_module_contract_test
```

1. In your algorithm repository, implement a Cyber `Component` or
   `TimerComponent` (see `products/hello_module/hello_component.cc` or
   `tools/products/tests/alpha.cc`),
   a `.dag`, and a default `.conf`, and expose a `runtime_module` (with a
   unique `module_name` per product):

   ```cpp
   // my_algo_component.cc
   #include <memory>
   #include "cyber/component/component.h"
   #include "cyber/component/timer_component.h"
   #include "wheelos_msgs/chassis_msgs/chassis.pb.h"

   class MyAlgo : public apollo::cyber::TimerComponent {
    public:
     bool Init() override {
       writer_ = node_->CreateWriter<apollo::canbus::Chassis>("/my_algo/out");
       return writer_ != nullptr;
     }
     bool Proc() override {
       auto msg = std::make_shared<apollo::canbus::Chassis>();
       msg->set_speed_mps(0.0F);
       return writer_->Write(msg);
     }
    private:
     std::shared_ptr<apollo::cyber::Writer<apollo::canbus::Chassis>> writer_;
   };
   CYBER_REGISTER_COMPONENT(MyAlgo)
   ```

   ```starlark
   # BUILD
   load("@core//runtime:runtime.bzl", "runtime_module")
   load("@rules_cc//cc:defs.bzl", "cc_binary")

   cc_binary(
       name = "libmy_algo_component.so",
       srcs = ["my_algo_component.cc"],
       linkshared = True,
       deps = [
           "@core//cyber",
           "@wheelos_msgs//wheelos_msgs/chassis_msgs:chassis_cc_proto",
       ],
   )

   runtime_module(
       name = "my_algo",
       components = [":libmy_algo_component.so"],
       confs = glob(["conf/**"]),
       dags = glob(["dag/**"]),
   )
   ```

   ```text
   # dag/my_algo.dag (module_library resolves under <runtime>/lib/)
   module_config {
     module_library: "libmy_algo_component.so"
     timer_components {
       class_name: "MyAlgo"
       config {
         name: "my_algo"
         interval: 100
       }
     }
   }
   ```

2. Declare it in the peer product repository's `MODULE.bazel` (and add an opt-in
   `--override_module` line in `.bazelrc.dev` for local development):

   ```starlark
   bazel_dep(name = "my_algo", version = "0.1.0")
   ```

3. Add `@my_algo//:my_algo` to `runtime_product(modules = [...])` in
   `products/<product>/BUILD`, and add a matching `<module>` entry with a
   unique `process_name` in `launch/<product>/<product>.launch`.
4. Add unit tests and a product contract test, then build and release with
   `scripts/bzlmod.py`.

### Add a new chassis or hardware driver

Register external vehicle brands through `hardware.vehicle`'s factory registry
(see `agro`'s `hardware/syd_tractor/` pattern) instead of forking
`hardware.vehicle`. Keep `hardware.camera` and other drivers isolated from
unrelated SDKs and algorithm dependencies.

### Add or override configuration

`runtime_product.files` performs **exact-path whole-file replacement** (not
field-level merging) for files under `conf/`, `dag/`, and `launch/`:

```starlark
runtime_product(
    name = "my_robot",
    modules = ["@wheelos_control//modules/control", "@my_algo//:my_algo"],
    files = {
        "conf/control.conf": "conf/control/control.conf",
        "//configs/platforms/my_chassis:vehicle_param": "conf/vehicles/default/vehicle_param.pb.txt",
        "launch/my_robot.launch": "launch/my_robot/my_robot.launch",
    },
)
```

- Place reusable chassis/platform parameters under `configs/platforms/<machine>/`.
- `bin/` and `share/core/` are reserved paths; never edit generated files in
  `bazel-bin/` as persistent configuration.
- There is no built-in site-wide overlay loader (such as `/opt/<product>/site/`);
  for per-vehicle calibration overrides, pass explicit absolute paths from the
  module or launch configuration.

#### Vehicle parameters

The Apollo-Lite example vehicle template is
`configs/platforms/default/vehicle_param.pb.txt`. Copy it into a product
platform directory and map it explicitly:

```bash
mkdir -p products/my_robot/configs/platforms/my_chassis
cp configs/platforms/default/vehicle_param.pb.txt \
  products/my_robot/configs/platforms/my_chassis/vehicle_param.pb.txt
```

Edit the product copy for wheelbase, track width, wheel radius, steering limits,
acceleration/brake limits, axle edges, and steering latency. The deployed key
must match `--vehicle_config_path=conf/vehicles/default/vehicle_param.pb.txt`
or the product may use an explicit absolute external path.

#### CAN, GNSS, LiDAR, and camera configuration

Start from the repository examples and replace every placeholder for the target
vehicle or sensor:

| Component | Verified example |
| --- | --- |
| CAN / vehicle | `pkgs/hardware/vehicle/conf/canbus_conf.pb.txt` |
| GNSS / IMU | `pkgs/hardware/gnss/conf/gnss_conf.pb.txt` |
| Camera device | `pkgs/hardware/camera/conf/camera_front_12mm.pb.txt` |
| LiDAR | `pkgs/hardware/lidar/conf/lidar_config.pb.txt` |
| LiDAR extrinsics | `pkgs/hardware/lidar/velodyne/params/velodyne16_novatel_extrinsics_example.yaml` |

Example sensor edits:

```text
# camera_front_12mm.pb.txt
camera_dev: "/dev/camera/front_12mm"
frame_id: "camera_front_12mm"
width: 1920
height: 1080
frame_rate: 20
channel_name: "/apollo/sensor/camera/front_12mm/image"
```

```text
# gnss_conf.pb.txt
data.serial.device: "/dev/ttyACM0"
rtk_to.serial.device: "/dev/ttyACM1"
command.serial.device: "/dev/ttyACM2"
proj4_text: "+proj=utm +zone=<zone> +ellps=WGS84 +units=m +no_defs"
```

```text
# lidar_config.pb.txt or brand-specific config
frame_id: "<lidar_frame>"
pointcloud_channel: "/apollo/sensor/<lidar>/PointCloud2"
calibration_file: "assets/lidar/<device>_calibration.yaml"
```

The LiDAR YAML files under `pkgs/hardware/lidar/*/params/` are calibration
examples containing `header.frame_id`, `child_frame_id`, `translation`, and
`rotation`. Preserve the frame names used by static transforms and DAG readers;
do not copy example extrinsics to a deployed vehicle. Camera intrinsics and
camera-LiDAR extrinsics must come from a reviewed calibration procedure and be
packaged under `assets/camera/` or `assets/calibration/` in the product repo.

#### Algorithm configuration

Algorithm parameters belong in the owning module or product override file.
For example, the simulation product owns
`products/minimal_sim/conf/simulation.conf`; the control/localization packages
own their module `conf/` directories. To override an algorithm parameter:

```text
# products/<product>/conf/<module>/<module>.conf
# Keep units and field names exactly as defined by the module proto/flag.
<module_parameter_name>=<value>
```

Do not duplicate a module parameter in several product files. Choose one
owner and one runtime destination, then add a contract test asserting the
selected target path and required safety values.

### Add maps and models

- **Small static assets / test fixtures:** include them via
  `runtime_module(..., assets = [...])` or
  `files = {"models/model.bin": "assets/models/<module>/model.bin"}`. C++ code
  resolves asset keys relative to `<runtime>/assets/`.
- **Large maps, ONNX files, and TensorRT engines:** version and store them
  outside the runtime tarball (with checksums), mount them at runtime, and pass
  explicit paths in config. Never commit or package `.record`, `.log`, or large
  model artifacts into the base runtime. TensorRT engines are bound to the
  target GPU and JetPack/CUDA versions.
- **Generating map simulation/topology outputs:** use
  `pkgs/tool_kit/modules/tools/gen_map/gen_all_map.sh <source_map_dir> <output_root_dir>`
  (set `TOPO_CREATOR=/path/to/topo_creator` if not on `PATH`).

---

## 4. Cyber Tools: Build, Run, and Usage

### Build and activate Cyber tools

Core tools are built automatically into every `runtime_product` (including
`minimal_sim` and `//tools/system:runtime`). To build Core tools standalone
from the `wheelos_core` checkout:

```bash
# Development runtime (tools + CPU examples)
bazel build //:core
source bazel-bin/core/bin/setup.bash

# Tools-only Debian package
bazel build --config=release //:core_deb
```

When using an Apollo-Lite runtime, simply source its `bin/setup.bash` once per
terminal to put all Cyber tools on `PATH` and configure `WHEELOS_RUNTIME_ROOT`,
`LD_LIBRARY_PATH`, and `PYTHONPATH`.

### Built-in Core CLI reference

| Tool | Purpose | Common commands |
| --- | --- | --- |
| `mainboard` | Process host loading `.dag` component libraries | `mainboard -d dag/<mod>/<mod>.dag` |
| `cyber_launch` | Start/stop multi-process XML launch topologies | `cyber_launch start launch/<p>/<p>.launch`, `cyber_launch stop launch/<p>/<p>.launch` |
| `cyber_diag` | Runtime environment, IPC, network, disk, and topology diagnostics | `cyber_diag`, `cyber_diag --check env,ipc,net,disk`, `cyber_diag --topology --json` |
| `cyber_monitor` | Live terminal UI for channels, frequencies, and payloads | `cyber_monitor` |
| `cyber_channel` | Inspect and stream channels | `cyber_channel list`, `info <ch>`, `echo <ch>`, `hz <ch>`, `bw <ch>`, `type <ch>`, `find <msg_type>` |
| `cyber_node` | Inspect active Cyber nodes | `cyber_node list`, `cyber_node info <node>` |
| `cyber_service` | Inspect active RPC services | `cyber_service list`, `cyber_service info <service>` |
| `cyber_recorder` | Record, inspect, play, split, and recover `.record` files | See examples below |

Common `cyber_recorder` workflows (source-verified flags from
`pkgs/core/cyber/tools/cyber_recorder/main.cc`):

```bash
# Inspect record metadata (human-readable or JSON)
cyber_recorder info /tmp/test.record
cyber_recorder info --json /tmp/test.record

# Record selected channels (-a for all, -c to include, -k to exclude, -o output)
cyber_recorder record -c /apollo/sensor/gnss/odometry /apollo/canbus/chassis -o /tmp/test.record
cyber_recorder record --config /path/to/recorder.yaml --min-free-mb 2048 -o /tmp/test.record

# Replay with simulated clock (-f input, --clock publishes /clock, -l loops, -r rate)
cyber_recorder play -f /tmp/test.record --clock

# Split or recover a record
cyber_recorder split -f /tmp/test.record -o /tmp/split.record -b <begin> -e <end>
cyber_recorder recover -f /tmp/corrupt.record -o /tmp/recovered.record
```

Optional shell completion is shipped by `wheelos_core` at
`cyber/tools/cyber_tools_auto_complete.bash`.

### Extended tools in owning repositories

All former `modules/tools/` utilities live in their owning repositories (there
is no `modules/` directory in Apollo-Lite):

| Tool | Location | Purpose |
| --- | --- | --- |
| `roadlog` / `visualizer` / `vehicle_calibration` / `whl-tools` / `whl_toolbox` | `pkgs/tool_kit/modules/tools/` | Triggered recording, Qt visualizer, calibration, developer utilities |
| `whl-debug` | `pkgs/tool_kit/modules/tools/whl-debug/` | Online/offline record field extraction |
| `whl-mock` | `pkgs/tool_kit/modules/tools/whl-mock/` | Message templates, publisher, routing/traffic-light mocks (`--map_file` or `WHEELOS_MAP_FILE`) |
| `gen_map` | `pkgs/tool_kit/modules/tools/gen_map/` | Sim-map and routing topology generation |
| `whl-remote` | `pkgs/tool_kit/modules/tools/whl-remote/` | Host remote-access setup scripts |
| `whl-tf-tools` | `pkgs/transform/tools/whl-tf-tools/` | TF query, visualization, and matrix conversion |
| `whl-can` | `pkgs/hardware/vehicle/tools/whl-can/` | Keyboard CAN controller, chassis echo, automated CAN tests |
| `whl-nanoradar-visualizer` | `pkgs/hardware/radar/tools/whl-nanoradar-visualizer/` | Browser visualizer for NanoRadar |
| `whl-stream` | `pkgs/hardware/camera_gst/tools/whl-stream/` | Jetson/GStreamer camera UDP streaming helper |

---

## 5. Troubleshooting

| Symptom | Likely cause | Fix |
| --- | --- | --- |
| `Python.h: No such file or directory` in `protobuf` | Old `dev-x86_64-22.04-cpu` image built before `python3-dev` was added to `docker/build/Dockerfile` | Rebuild the image (`GEOLOC=cn bash docker/build/build_docker.sh cpu`) or align `protobuf` version |
| `HTTP 500` uploading to `127.0.0.1:19090` | Local `bazel-remote` storage error or stale `.bazelrc.user` endpoint | Pass `--remote_cache=` or switch to `--config=disk_cache`; inspect `docker logs bazel-remote` |
| `FFmpeg libraries ... not found under /usr` | Building `hardware.camera` inside the `cpu` image | Switch to `WHEELOS_MODE=hw-media` or configure `FFMPEG_MODE=development` |
| `module wheelos_<x> not found in registries` in `dev` mode | Missing checkout or `.bazelrc.dev` override (for example `wheelos_tool_kit` transitives) | Run `vcs import pkgs < wheelos.repos` and `python3 scripts/ci/check_l0_boundaries.py --require-repos` |
| `cyber_diag` reports `ipc.shm` full or missing | Insufficient container shared memory | Ensure container runs with `--shm-size=2g` and `--ipc=private` |
| No messages on `cyber_channel hz` / empty `cyber_node list` | `bin/setup.bash` not sourced or mismatched `CYBER_DOMAIN_ID` | Run `source <runtime>/bin/setup.bash` in every terminal and verify `cyber_diag --topology` |
| `Integration root must not contain modules/` | Legacy `modules/` directory reintroduced in Apollo-Lite | Move tools to `wheelos_tool_kit` or their owning repository |

---

## 6. Implementation Status and Roadmap

| Stage | Status | Acceptance / remaining work |
| --- | --- | --- |
| P0 - x86 Golden Path | **Partially complete** | `hello_module` and `minimal_sim` contract/tar/preflight/Cyber diagnostics pass in the x86 container; keep a formal CI Golden Path and publish a tested image as the remaining work |
| P1 - L0 dependency baseline | **Future milestone** | Remove remaining tool-kit and upstream coupling, align shared dependency versions, commit the lockfile, and validate immutable registry/release builds |
| P2 - secondary-development template | **Complete** | `products/hello_module/` provides a compileable, testable, packagable `TimerComponent` product template |
| P3 - semantic contracts | **Complete** | Minimal-sim frame/time/unit/channel contracts and exact-process contract assertions are documented and tested |
| P4 - preflight gate | **Complete** | `scripts/preflight.py` checks runtime layout, safe assignments, embedded artifacts, checksums, DAG/launch paths, and optional live Cyber diagnostics |

P0 and P1 should be treated as roadmap milestones, not as substitutes for
real hardware, Orin, sensor, calibration, or road validation.

---

## 7. Repository Layout & Known Upstream Gaps

| Path | Responsibility |
| --- | --- |
| `MODULE.bazel`, `MODULE.bazel.lock`, `.bazelrc*`, `wheelos.repos` | Bzlmod foundation dependencies, consumer modes, and dev source checkouts |
| `configs/platforms/` | Reusable chassis/vehicle parameter templates |
| `products/minimal_sim/` | Minimal closed-loop baseline product and contract test |
| `products/hello_module/` | Minimal runnable secondary-development template |
| `scripts/preflight.py` | Automated startup safety, layout, and checksum gate |
| `tools/platforms/` | Target platform definitions (`linux_amd64`, `linux_arm64`, `jetson_orin_platform`) and GPU/platform helpers |
| `tools/products/` | Build profiles (`--config=product_minimal_sim`, platform flags) |
| `tools/hardware/` | Hardware profile selection and runtime assembly |
| `tools/system/` | Shared Core runtime assembly, generic launch fixtures, and isolated integration test |
| `tools/transform/` | Transform runtime assembly example |
| `docker/` | Host setup, multi-stage Dockerfile, and `enter_container.sh` lifecycle CLI |
| `scripts/bzlmod.py` | Isolated `dev`/`registry`/`lock-update`/`release`/`snapshot` entrypoint |
| `scripts/ci/check_l0_boundaries.py` | Boundary, override-parity, no-`modules/`, and drift gate |

Known upstream/environment items tracked outside this repository:

- **`wheelos_tool_kit` ownership split:** `wheelos_planning` and the
  algorithm-specific calibration/toolbox/visualizer targets have been moved out
  or removed from the foundation package. Algorithm-specific tools now live in
  `wheelos_perception`, `wheelos_lidar_perception`,
  `wheelos_camera_perception`, `wheelos_localization`, `wheelos_hmi`, or
  `wheelos_world_model`; see `pkgs/tool_kit/README.md`.
- **L0 shared dependency drift:** align `protobuf` (`27.1` / `29.0.bcr.1` /
  `36.2`), `abseil-cpp`, `eigen`, `gflags`, `googletest`, `rules_cc`,
  `rules_python`, and `yaml-cpp` across upstream repos before publishing a
  locked BCR release.
- **Container image rebuild:** `docker/build/Dockerfile` now includes
  `python3-dev` in `build-base` (required by protobuf's Python extension);
  rebuild the local `dev-x86_64-22.04-cpu` image before running compiled
  `minimal_sim_contract_test` builds.
- **Pending upstream commits:** commit migrated tools in `pkgs/tool_kit`,
  `pkgs/transform`, and `pkgs/hardware` before pushing the `modules/` removal
  in this repository.
