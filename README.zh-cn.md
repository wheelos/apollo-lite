<div align="center">

<h1>
  <a href="#"><img src="docs/images/wheelos.jpg" width="100%" alt="WheelOS"/></a>
</h1>

**WheelOS / Apollo-Lite 通用自动驾驶产品（Core + Hardware + 工具链）**

[English](README.md) | [中文](README.zh-cn.md)

[![代码检查](https://github.com/wheelos/apollo-lite/actions/workflows/lint-format.yml/badge.svg?branch=main)](https://github.com/wheelos/apollo-lite/actions/workflows/lint-format.yml)
[![许可证](https://img.shields.io/github/license/wheelos/apollo-lite)](LICENSE)

</div>

## 仓库定位

Apollo-Lite 是一个 **通用低速/开放空间自动驾驶产品仓**：提供 WheelOS 运行时（`wheelos_core`）、硬件适配层（`hardware.*`）、工具链和最小闭环验证产品（`//products/minimal_sim:minimal_sim`）。`agro` 是同层的农业场景产品仓；两者共同消费 WheelOS/Bzlmod，并各自拥有算法、配置、地图、模型和发布产物。

## 快速开始

进入受管开发容器，测试、构建并启动 `minimal_sim`：

```bash
bash docker/enter_container.sh
python3 scripts/bzlmod.py dev test --config=product_minimal_sim \
  //products/minimal_sim:minimal_sim_contract_test
python3 scripts/bzlmod.py dev build --config=product_minimal_sim \
  //products/minimal_sim:minimal_sim //products/minimal_sim:minimal_sim_tar

source bazel-bin/products/minimal_sim/minimal_sim/bin/setup.bash
cyber_launch start launch/minimal_sim/minimal_sim.launch
```

检查架构边界与依赖漂移：

```bash
python3 scripts/ci/check_l0_boundaries.py --require-repos
```

## 按目标进入文档

| 目标 | 入口 |
| --- | --- |
| 编译、运行、发布与二次开发 | [开发、发布与二次开发指南](docs/build-release.md) |
| 准备宿主机并进入开发容器 | [环境准备](docs/setup.md) |
| 运行时布局与产品契约 | [Core 运行时契约](pkgs/core/runtime/README.md) |
| 产品构建档位 | [产品构建](tools/products/README.md) |
| 选择硬件或传感器后端 | [硬件构建](tools/hardware/README.md) |
| 组装统一的 Cyber 系统 | [系统组装](tools/system/README.md) |
| Transform 运行时示例 | [Transform 运行时](tools/transform/README.md) |
| 运维、调试与标定工具 | [Tool Kit](pkgs/tool_kit/README.md) |
| 参与开发或定位故障 | [Agent Guide](AGENTS.md) |
| 浏览全部仓库文档 | [文档地图](docs/README.md) |

## 目录职责

| 路径 | 职责 |
| --- | --- |
| [`MODULE.bazel`](MODULE.bazel)、[`wheelos.repos`](wheelos.repos) | 基础 Bzlmod 依赖与开发源码清单 |
| [`configs/platforms/`](configs/platforms/) | 可复用平台/车辆参数模板 |
| [`products/minimal_sim/`](products/minimal_sim/) | 最小闭环验证产品与契约测试 |
| [`tools/platforms/`](tools/platforms/BUILD) | 目标平台定义（`linux_amd64`、`linux_arm64`） |
| [`tools/products/`](tools/products/profiles.bazelrc) | 构建档位（`--config=product_minimal_sim`、平台选项） |
| [`tools/hardware/`](tools/hardware/README.md) | 硬件配置选择与运行时组装 |
| [`tools/system/`](tools/system/README.md) | 统一 Core 运行时组装、系统启动文件与测试 |
| [`tools/transform/`](tools/transform/README.md) | Transform 运行时组装示例 |
| [`docker/`](docker/) | 宿主机配置、容器镜像与生命周期 |
| [`scripts/bzlmod.py`](scripts/bzlmod.py) | 隔离的 `dev`/`registry`/`lock-update`/`release`/`snapshot` 入口 |
| [`scripts/ci/check_l0_boundaries.py`](scripts/ci/check_l0_boundaries.py) | 架构边界、override 一致性与漂移门禁 |
| [`docs/`](docs/README.md) | 客户指南、环境准备与文档地图 |

## 范围与安全边界

- 安装和 `source bin/setup.bash` 不会启动任何组件。
- 硬件和传感器启动需要经过审核的 DAG、配置与标定。
- 正式交付必须使用不可变源码版本、同步的 `MODULE.bazel.lock` 与正式 Bzlmod registry。
- 道路、HIL 和车辆执行器操作必须经过显式批准并遵循安全流程。

## 许可证

Apollo-Lite 使用 [Apache License 2.0](LICENSE)。

合作与商务联系：`daohu527@gmail.com`。
