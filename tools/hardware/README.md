# Hardware-profile builds

For the peer-product build entrypoint, see [product builds](../products/README.md).
The commands below expose advanced hardware selections and overlay packaging.

Build a profile inside the managed development container as the mapped user:

```bash
bazelisk build --config=dev --config=hw_x86_devkit //tools/hardware:runtime
bazelisk test --config=dev --config=hw_x86_devkit //tools/hardware:runtime_manifest_test
```

Building and the manifest test do not start devices or Cyber processes.

The `pkgs/hardware` Git checkout contains independent Bzlmod roots:
`camera/`, `camera_gst/`, `canbus/`, `vehicle/`, `lidar/`, `radar/`, `gnss/`,
`hal/`, `image_decompress/`, `audio/`, `video/`, and `build/`, named
`hardware.<function>`. They are real modules, not aliases
of one umbrella dependency. `pkgs/transform` is `wheelos_transform`.
`.bazelrc.dev` overrides each module root; the product `MODULE.bazel` declares
its full inventory. A camera-only consumer declares `hardware.camera` without
resolving CAN, vehicle or LiDAR SDK modules. Shared settings live in
`hardware.build`; vehicle and CAN-based radar depend on `hardware.canbus`.
This Starlark-only support module owns shared build settings. SDK installation
uses official rules_pkg mappings, without a legacy installation interface.
It does not depend on transform or functional drivers.
GNSS depends on `hardware.hal`. Image decompression and GStreamer camera have
their own module identities; neither is an implicit dependency of V4L2 camera.
Code is directly in each module root (for example
`pkgs/hardware/audio/microphone_component.cc`); there is no physical
`modules/drivers` nesting. Native Bazel header/Proto prefixes preserve logical
include/import names. Runtime paths are explicitly contributed under the common
`conf/`, `dag/`, `launch/`, and `share/` roots; source paths and Bzlmod
repository names do not affect deployment paths.
These new modules have not been published to a registry.
Normal registry/release mode is not available until their source revisions
and registry entries are published. Do not copy the checkout directories into
a binary distribution.

`hw_x86_devkit` selects camera, SocketCAN, Huace GNSS, Hesai, and Devkit.
`hw_orin_devkit` instead selects camera_gst and the existing Jetson Orin
platform. It requires the Orin toolchain and system libraries; selecting an
ARM platform on x86 is not itself a cross-compilation toolchain.

Profiles are versioned in `profiles.bazelrc`. Individual choices can be
overridden with typed flags:

```bash
python3 scripts/bzlmod.py dev build --config=cpu --config=opt \
  --config=hw_x86_devkit //tools/hardware:hardware \
  --@hardware.build//tools/hardware:gnss=novatel \
  --@hardware.build//tools/hardware:lidar_livox=true
```

LiDAR flags are independent: this example selects **both** Hesai and Livox.
Disable the former explicitly to replace it. A profile name identifies the
preset, while `manifest.json` records the effective overrides.

Legacy shorthand commands have been removed; use pure Bazel profiles and
`scripts/bzlmod.py` as described in [product builds](../products/README.md).
`--define=vehicle=devkit` still selects the legacy vehicle factory when the
typed vehicle flag is `legacy`. Conflicting typed/legacy choices are rejected
by the hardware root. A selected vehicle cannot use `canbus=none`.
If a local rc still sets `--define=vehicle=devkit`, explicitly change that
define too when choosing another vehicle or `none`; it is not silently ignored.

## Runtime composition and delivery

The profile composes separate Core `runtime_module` contributions. Product
owners must use the exported selector, rather than adding the old metadata-only
`//tools/hardware/runtime:hardware` target alone:

```starlark
load("//tools/hardware:runtime.bzl", "selected_hardware_modules")
load("@core//runtime:runtime.bzl", "runtime_product")

runtime_product(
    name = "robot",
    modules = selected_hardware_modules() + [
        "@wheelos_common//modules/common/util:proj",
    ],
)
```

PROJ is required when GNSS is selected; its contribution installs `assets/proj/`.
The profile retains independent LiDAR selections and generates example GNSS and
vehicle configurations. These are not discovered device settings: review ports,
CAN, receiver parameters, projection, and calibration before any operation.
The generated GNSS example intentionally omits `proj4_text`; the product must
replace it with a site-specific metric projection before GNSS initialization.
Global flags belong to the product; hardware flag files no longer chain a
checkout-relative global flagfile.
The generated configurations are `conf/gnss/gnss_conf.pb.txt` and
`conf/vehicle/canbus_conf.pb.txt`; their source examples are retained at
`share/gnss/examples/gnss_conf.pb.txt` and
`share/vehicle/examples/canbus_conf.pb.txt`.

`//tools/hardware:runtime` assembles a runtime directory and
`//tools/hardware:package` archives that same layout. Source
`bazel-bin/tools/hardware/runtime/bin/setup.bash` before using its tools.
Components are under `lib/`; configuration and DAGs are under their module
namespaces (`conf/gnss/`, `dag/lidar/`, etc.). No runtime rule starts a device.
The old `run`, `install_dir`, and `package_files` targets were removed with the
old Core runtime API.

A loader-only smoke check exists in `runtime_smoke.py`, but it starts
mainboard and must run only in a separately authorized private IPC/network
environment. Never run it in the shared development container.

Individual LiDAR brands share the `lidar` namespace, and radar brands share
`radar`. Do not put two individual contributions in the same product; use the
aggregate LiDAR or radar contribution. LiDAR example assets are installed in
`assets/lidar/`; some example configurations still name external, unavailable
calibrations and must be replaced with device-specific inputs.
`launch/camera/camera_and_video.launch` additionally requires the product to
select `@hardware.video//:video`.

## Validation and timing

```bash
python3 -m unittest discover -s scripts/ci/tests -p test_apollo_lint.py -v
python3 -m unittest discover -s scripts/ci/tests -p test_hardware_profile.py -v
python3 scripts/ci/hardware_build_benchmark.py \
  --output-dir /apollo/data/log/hardware_build_validation/repeated \
  --rebuild-local-sources
```

The benchmark preserves shared caches, warms each variant once, then retains
all three wall-clock samples, commands, BEP events, and Bazel profiles. It
stops on the first failure. Warm timings are not cold compile measurements.
Run builds sequentially on an otherwise idle machine for stronger attribution.
The optional local-source probe adds a fresh, unused per-file macro to matched
hardware-owned compilation actions, including bundled RTKLib sources. Each variant uses a
different probe value to prevent cross-variant action-cache reuse. Third-party
caches remain intact. This measures a scoped source-tree rebuild, **not** a
cold SDK/toolchain build; a single rebuild sample is not a statistical estimate.

The design, source evidence, staged acceptance, and measured limitations live
in [the durable build context](../../ad_agents/context/framework/build/hardware-profile-builds.md).
