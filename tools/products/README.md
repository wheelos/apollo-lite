# Peer-product builds and runtime assembly

Apollo-Lite uses pure Bazel `--config=` profiles and `scripts/bzlmod.py`
instead of `apollo.sh`. The sole in-repo baseline product is
`//products/minimal_sim:minimal_sim`. Customer products (including low-speed
and agricultural applications) belong in separate repositories that consume
WheelOS via Bzlmod.

## Build, test, and package `minimal_sim`

```bash
python3 scripts/bzlmod.py dev test --config=product_minimal_sim \
  //products/minimal_sim:minimal_sim_contract_test
python3 scripts/bzlmod.py dev build --config=product_minimal_sim \
  //products/minimal_sim:minimal_sim \
  //products/minimal_sim:minimal_sim_tar
```

Activate and run:

```bash
source bazel-bin/products/minimal_sim/minimal_sim/bin/setup.bash
cyber_launch start launch/minimal_sim/minimal_sim.launch
```

## Runtime declarations

Core owns the rules in `@core//runtime:runtime.bzl`. Each module supplies a
`runtime_module`; a `runtime_product` composes those contributions with Core
tools, Python runtime, and configuration. See the
[Core runtime contract](../../pkgs/core/runtime/README.md) and the
[peer-product build, release, and extension guide](../../docs/build-release.md)
for module composition, config replacement, map/model integration, and release
instructions.
