<div align="center">

<h1>
  <a href="#"><img src="docs/images/wheelos.jpg" width="100%" alt="WheelOS"/></a>
</h1>

**WheelOS / Apollo-Lite general autonomous-driving product**

[English](README.md) | [中文](README.zh-cn.md)

[![Lint and format](https://github.com/wheelos/apollo-lite/actions/workflows/lint-format.yml/badge.svg?branch=main)](https://github.com/wheelos/apollo-lite/actions/workflows/lint-format.yml)
[![License](https://img.shields.io/github/license/wheelos/apollo-lite)](LICENSE)

</div>

## What this repository provides

Apollo-Lite is a **general autonomous-driving product repository** built on
WheelOS (`wheelos_core`, `hardware.*`, and the toolchain), and provides general
low-speed/open-space algorithms and scenarios. `agro` is a peer product
repository with agricultural scenarios. Both use the same
`runtime_module` → `runtime_product` → `bin/setup.bash` contract and consume
WheelOS Bzlmod modules, while owning their own product composition.

## Three-Layer Reference Design

| Layer | Responsibility |
| --- | --- |
| **Scenario / Peer Product Entry** | Industrial, agriculture, mobile robotics, and other validated product scenarios |
| **WheelOS Autonomy SDK** | Replaceable perception, localization, planning, and control components |
| **WheelOS Core** | Runtime, zero-copy, hardware abstraction, build/deploy, time/data, diagnostics |

## Quick start

Enter the managed development container and build/run `minimal_sim`:

```bash
bash docker/enter_container.sh
python3 scripts/bzlmod.py dev test --config=product_minimal_sim \
  //products/minimal_sim:minimal_sim_contract_test
python3 scripts/bzlmod.py dev build --config=product_minimal_sim \
  //products/minimal_sim:minimal_sim //products/minimal_sim:minimal_sim_tar

source bazel-bin/products/minimal_sim/minimal_sim/bin/setup.bash
cyber_launch start launch/minimal_sim/minimal_sim.launch
```

Check architecture boundaries and dependency drift:

```bash
python3 scripts/ci/check_l0_boundaries.py --require-repos
```

## Choose your path

| Goal | Start here |
| --- | --- |
| Build and run | [Build and run](docs/build-release.md#1-build-and-run) |
| Release, install binaries, and test | [Release, binary installation, and testing](docs/build-release.md#2-release-binary-installation-and-testing) |
| Add modules, configs, maps, and models | [Secondary development](docs/build-release.md#3-secondary-development) |
| Build, run, and use Cyber tools | [Cyber tools](docs/build-release.md#4-cyber-tools-build-run-and-usage) |
| Prepare the host and manage containers | [Host setup](docs/setup.md) |
| Runtime layout and product contract | [Core runtime contract](pkgs/core/runtime/README.md) |
| Product, hardware, and system assemblies | [Products](tools/products/README.md), [Hardware](tools/hardware/README.md), [System](tools/system/README.md), [Transform](tools/transform/README.md) |
| Operational, debug, and calibration tools | [Tool Kit](pkgs/tool_kit/README.md) |
| Contribute code or investigate failures | [Agent Guide](AGENTS.md) |
| Browse all documentation | [Documentation map](docs/README.md) |

## Repository map

| Path | Responsibility |
| --- | --- |
| [`MODULE.bazel`](MODULE.bazel), [`wheelos.repos`](wheelos.repos) | Foundation Bzlmod dependencies and dev source checkouts |
| [`configs/platforms/`](configs/platforms/) | Reusable platform/vehicle parameter templates |
| [`products/minimal_sim/`](products/minimal_sim/) | Minimal closed-loop baseline product and contract test |
| [`products/hello_module/`](products/hello_module/README.md) | Minimal runnable template for custom Cyber modules |
| [`scripts/preflight.py`](scripts/preflight.py) | Automated pre-launch layout, safety-default, and checksum gate |
| [`tools/platforms/`](tools/platforms/BUILD) | Target platform definitions (`linux_amd64`, `linux_arm64`) |
| [`tools/products/`](tools/products/profiles.bazelrc) | Build profiles (`--config=product_minimal_sim`, platform flags) |
| [`tools/hardware/`](tools/hardware/README.md) | Hardware profile selection and runtime assembly |
| [`tools/system/`](tools/system/README.md) | Shared Core runtime assembly, system launch fixtures, and tests |
| [`tools/transform/`](tools/transform/README.md) | Transform runtime assembly example |
| [`docker/`](docker/) | Host setup, container definitions, and lifecycle |
| [`scripts/bzlmod.py`](scripts/bzlmod.py) | Isolated `dev`/`registry`/`lock-update`/`release`/`snapshot` entrypoint |
| [`scripts/ci/check_l0_boundaries.py`](scripts/ci/check_l0_boundaries.py) | Architecture boundary, override parity, and drift gate |
| [`docs/build-release.md`](docs/build-release.md) | Canonical English guide: build, run, release, secondary dev, and Cyber tools |
| [`docs/`](docs/README.md) | Setup guides and documentation map |

## Scope and safety

- Installation and `source bin/setup.bash` never start components.
- Hardware and sensor startup requires reviewed DAGs, configuration, and calibration.
- Release delivery requires immutable source versions, synced `MODULE.bazel.lock`, and the formal Bzlmod registry path.
- Road, HIL, and control-actuation runs require explicit approval and the applicable safety procedure.

## License

Apollo-Lite is licensed under the [Apache License 2.0](LICENSE).

For collaboration and business inquiries, contact `daohu527@gmail.com`.
