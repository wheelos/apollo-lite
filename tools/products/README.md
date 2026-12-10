# Product builds and runtime assembly

## Status

`devkit-x86` and `devkit-x86-ndt` are example **build inventories**, not
qualified deployments. The corresponding `//products/low_speed:devkit_x86`
and `:devkit_x86_ndt` runtime products and their explicit archive targets are
declared, but are **blocked by algorithms that have not yet migrated to the
Core runtime module contract**, including Planning. They are not validated
runtime or production release artifacts.

To inspect or build an inventory in the managed development container:

```bash
bash apollo.sh profiles
bash apollo.sh build --product=devkit-x86 --show
bash apollo.sh build --product=devkit-x86
bash apollo.sh build --hardware=hw_x86_devkit \
  --modules=rtk_localization,open_space_planning,control --compute=cpu
```

`--show` performs Bazel analysis only. Custom selections require
`--compute=cpu|gpu`; `--mode=opt|dbg`, `--jobs`, `--cpus`, and `--rams` are
available for inventory builds. Product inventory names are distinct from
runtime-product labels. Product or hardware selection does not authorize
device operation.

## Runtime declarations

Core owns the rules in `@core//runtime:runtime.bzl`. Each module supplies a
`runtime_module`; a `runtime_product` composes those contributions with Core
tools, Python runtime, and configuration. This is a template: replace the
placeholder labels and files with actual migrated module inputs.

```starlark
load("@core//runtime:runtime.bzl", "runtime_archive", "runtime_module", "runtime_product")
load("@rules_pkg//pkg:tar.bzl", "pkg_tar")

runtime_module(
    name = "example",
    components = [":libexample_component.so"],
    confs = [":example.conf"],
    dags = [":example.dag"],
)

runtime_product(
    name = "robot",
    modules = [":example"],
)

runtime_archive(
    name = "robot_archive",
    runtime = ":robot",
)

pkg_tar(
    name = "robot_tar",
    deps = [":robot_archive"],
    extension = "tar.gz",
)
```

`runtime_module` names scope config, DAG, launch, asset and module executable
destinations. Component libraries are placed in `lib/`. `runtime_product`
accepts explicitly mapped product `files`; see the
[Core runtime contract](../../pkgs/core/runtime/README.md) for directory,
override and ownership rules. Modules must supply `RuntimeModuleInfo`, and
conflicting inputs are rejected.

## Build, activate and archive

Once a product and all its modules are migrated, build its label and source
the resulting tree. For a hypothetical `//products/example:robot`:

```bash
python3 scripts/bzlmod.py dev build --config=cpu //products/example:robot
source bazel-bin/products/example/robot/bin/setup.bash
mainboard -d dag/example/example.dag
```

Alternatively, `bash apollo.sh build --product=//products/example:robot`
builds the same explicit label using development overrides. Run a reviewed
launch with `cyber_launch start <launch-path>`. Building and sourcing never
start components.

`runtime_archive` explicitly produces an uncompressed tar; `pkg_tar` above
creates a compressed archive. Build the explicitly declared package target
with the same selection and configuration as the runtime:

```bash
python3 scripts/bzlmod.py dev build --config=cpu //products/example:robot_tar
```

After extracting a reviewed archive, source its `bin/setup.bash` just as for
the source-built tree. No `_run`, `_install` or `_package` targets are
generated. `apollo.sh run`, `install`, `package`, and `release` are not
supported. A local development build or archive is not production release
qualification; that requires published dependencies, reviewed configuration,
and release acceptance.
