# Documentation map

This directory is the repository-level documentation entry point. Detailed
contracts remain in the owning module or tool directory; this page only routes
readers to the canonical location.

## First-time setup

- [Host setup and container lifecycle](setup.md)
- [Development container build](../docker/build/README.md)
- [Host configuration scripts](../docker/setup_host/README.md)

## Build, release, secondary development, and tools

- [Build and run](build-release.md#1-build-and-run)
- [Release, binary installation, and testing](build-release.md#2-release-binary-installation-and-testing)
- [Secondary development (modules, configs, maps, models)](build-release.md#3-secondary-development)
- [Cyber tools: build, run, and usage](build-release.md#4-cyber-tools-build-run-and-usage)
- [Product builds and runtime assembly](../tools/products/README.md)
- [Runtime layout and product contract](../pkgs/core/runtime/README.md)
- [Hardware profile builds](../tools/hardware/README.md)
- [Unified Cyber system assembly](../tools/system/README.md)
- [Transform runtime](../tools/transform/README.md)
- [Bzlmod and multi-repository development](../.agents/skills/multi-repo-dev/SKILL.md)
- [Offline vendor delivery](../.agents/skills/vendor/SKILL.md)

## Baseline configuration

- [Vehicle parameter template](../configs/platforms/default/vehicle_param.pb.txt)
- [Minimal simulation baseline product](../products/minimal_sim/BUILD)

## Relationship to scenario products

Apollo-Lite and `agro` are peer product repositories. Apollo-Lite provides
general autonomous-driving capabilities and a minimal closed-loop baseline;
`agro` provides agricultural platforms, implements, and scene adaptation.
Neither repo is a copy or downstream wrapper of the other; both are peer
product repositories sharing WheelOS mechanisms.

## Three-layer architecture

The repository follows the
[three-layer reference design](build-release.md#three-layer-reference-architecture):

1. **Scenario / peer-product entry** — validated industrial, agricultural,
   mobile-robotics, and other product compositions.
2. **WheelOS Autonomy SDK** — replaceable perception, localization, planning,
   and control components.
3. **WheelOS Core** — runtime, hardware abstraction, build/deploy, time/data,
   zero-copy, and diagnostics.

## Tools

Tools live in their owning repositories (there is no `modules/` directory in
this integration root):

- Shared ops/debug/mock/map-generation tools: [wheelos_tool_kit](../pkgs/tool_kit/README.md)
  (`whl-debug`, `whl-mock`, `whl-remote`, `gen_map`, `roadlog`, `visualizer`,
  `vehicle_calibration`, `whl-tools`, `whl_toolbox`).
- Vehicle CAN keyboard controller & automation tests:
  `pkgs/hardware/vehicle/tools/whl-can/`.
- NanoRadar browser visualizer:
  `pkgs/hardware/radar/tools/whl-nanoradar-visualizer/`.
- GStreamer camera streaming helper:
  `pkgs/hardware/camera_gst/tools/whl-stream/`.
- TF visualization, query & conversion tools:
  `pkgs/transform/tools/whl-tf-tools/`.

## Contributor and agent guidance

- [Repository Agent Guide](../AGENTS.md)
- [Agent resources](../.agents/README.md)
- [Skill index](../.agents/skills/README.md)
- [Workflow specifications](../.agents/workflows/README.md)
- [Agent tooling](../scripts/agents/README.md)
- [Copilot adapter](../.github/copilot-instructions.md)

## Source-generated documentation

Run `doxygen apollo.doxygen` with the repository
[Doxygen configuration](../apollo.doxygen) to write HTML to `.cache/docs`.
Generated output is not committed. Agent skills remain the procedure authority,
and the internal `ad_agents/context/` checkout remains the durable repository
knowledge authority for contributors who have access to it.

## Documentation ownership

| Content | Owner |
| --- | --- |
| Foundation goals, supported workflows and entry links | Root README and this map |
| Customer build, release, and extension guide | `docs/build-release.md` |
| Host/container procedures | `docs/setup.md` and `docker/` |
| Build profiles | `tools/products/profiles.bazelrc` |
| Runtime contract | `pkgs/core/runtime/README.md` |
| Baseline product | `products/minimal_sim/` |
| Tool usage | The owning repository (`@wheelos_tool_kit`, `@wheelos_transform`, `hardware.*`) |
| Agent policy, procedures and workflows | `AGENTS.md` and `.agents/` |
| Durable source-backed repository facts | Internal `ad_agents/context/` |
