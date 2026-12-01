# Forge Controls

[English](README.md) | [简体中文](README_zh.md)

## 节点接口与接线

把轨迹或夹爪目标转换为关节指令。两个控制器都读取实测关节状态，向目标发送方反馈进度与终态。

| 运行入口 | 输入 | 输出 | 常见上游类型 | 常见下游类型 |
| --- | --- | --- | --- | --- |
| `forge-joint-trajectory-controller` | `tick`, `joint_state`, `trajectory_goal`, `trajectory_cancel` | `joint_command`, `trajectory_feedback`, `trajectory_result` | 规划器 / 机器人 | 机器人 / 规划器 |
| `forge-gripper-action-controller` | `tick`, `joint_state`, `gripper_goal`, `gripper_cancel` | `joint_command`, `gripper_feedback`, `gripper_result` | 策略 / 机器人 | 机器人 / 策略 |

命令定义 · [pyproject.toml](packages/gripper_action_controller/pyproject.toml) (`forge-gripper-action-controller`) · [pyproject.toml](packages/joint_trajectory_controller/pyproject.toml) (`forge-joint-trajectory-controller`)

端口定义 · [controller.py](packages/gripper_action_controller/src/forge_gripper_action_controller/controller.py) · [node.py](packages/gripper_action_controller/src/forge_gripper_action_controller/node.py) · [controller.py](packages/joint_trajectory_controller/src/forge_joint_trajectory_controller/controller.py) · [node.py](packages/joint_trajectory_controller/src/forge_joint_trajectory_controller/node.py)

示例接线

- [examples/joint_trajectory_controller/dataflow.smoke.yaml](examples/joint_trajectory_controller/dataflow.smoke.yaml) — `trajectory_action_client/trajectory_goal` → `joint_trajectory_controller/trajectory_goal` · `joint_trajectory_controller/joint_command` → `trajectory_action_client/joint_command`

[FR3 示例中的夹爪控制器接线](https://github.com/PhyAgentOS/adapter-franka-fr3/blob/764d8c71a597da6b7a695d7ccce03359ebffc985/examples/03_workflows/paos_move_arm_by_ee/skill/profiles/franka_fake/dataflow.yaml)

### Endpoint 注册与 Tool 映射

本仓节点通过 Dora 端口接入，未注册 Forge ToolEndpoint。

### 版本适用范围

| 分支 | 运行环境 | 对应版本源码 |
| --- | --- | --- |
| `main` | Forge 2.x | [pyproject.toml](packages/joint_trajectory_controller/pyproject.toml) · [接口实现](packages/gripper_action_controller/src/forge_gripper_action_controller/node.py) |
| `stable/1.x` | Forge 1.x | [pyproject.toml](https://github.com/PhyAgentOS/operator-controls/blob/16a30dfe22d931edeef2612d16a9a051d6d63b4e/packages/joint_trajectory_controller/pyproject.toml) · [接口实现](https://github.com/PhyAgentOS/operator-controls/blob/16a30dfe22d931edeef2612d16a9a051d6d63b4e/packages/gripper_action_controller/src/forge_gripper_action_controller/node.py) |

默认分支的取消制动支持配置速度阈值与连续静止帧数，判断取消终态时请查看所部署分支的控制器实现。

## BREAKING CHANGE：Forge 2.x / Dora 1.x 迁移

本次从 Forge 1.x / Dora 0.4.x 升级需要协同部署。节点对接前必须对齐 Forge 包、Dora CLI/coordinator/daemon、本节点及上下游节点的版本；不支持在 Forge 1.x 部署中只替换单个节点。可执行产物也需要使用匹配环境重新构建和部署。仍使用旧技术栈的部署请保留在 `stable/1.x`。

本轮验证的 Python 基线为 `forge-msgs==2.1.0`、`Pillow==13.0.0`、`forge-common==2.1.0`、按需使用的 `forge-robot` / `forge-policy` / `forge-kinematics` / `forge-tool` 为 `2.0.0`，以及 `dora-rs==1.0.1`。同时遵守本仓库的 Python 和 SDK 平台要求。Forge 各包族独立发布，无需强行使用同一个版本号。Rust 节点继续使用已发布的 `forge_msgs` crate `2.0.0` 和 Dora `1.0.1`；Python Msgs `2.1.0` 不要求升级到尚未发布的 Rust `2.1.0`。消息命名空间 `forge_msgs.v1` 保持不变。

这里的 breaking change 指旧技术栈的部署迁移，不代表真机、真实模型或长时间运行已完成验收。实际测试和未完成项见[本轮验证报告](migration/msgs-2.1.0-report.json)。

提供 Forge/Dora 数据流可复用的关节轨迹控制器与夹爪动作控制器。

- `forge-joint-trajectory-controller`：处理轨迹目标、反馈、结果及取消。
- `forge-gripper-action-controller`：处理夹爪目标、反馈、结果及取消。
- `examples/` 中提供配置、模拟执行器及独立运行示例。

使用 Python 3.12，在根目录执行 `uv sync --frozen --all-packages --dev` 安装工作区。
两个入口均接受 `--config`；使用 `--help` 查看参数。

测试执行 `uv run pytest --import-mode=importlib packages`。
模拟执行器验证软件控制合同，真机连接、运动限制及最终发布包仍需独立验收。

## Forge 2.x 迁移

本分支准备节点版本 `2.0.0`，适配 Dora 1.x，迁移验证锁定 Dora `1.0.1`。使用正式 Forge 2.x 分发包；Common 至少为 `2.1.0`。此次更新包括依赖锁文件与各独立可执行入口。

每轮报告必须列出仓库、改动和测试证据，包括各节点的 `dora run` 记录，以及包含 `adapter-forge-gateway` 的串联测试。缺少硬件或模型的验收项保持待验证。源码 PR 不等于正式发布；整体验收通过后再同步 GitLab。

## 分版本发布

**发布规则（强制）：** 合并版本/锁文件修改 → 在已审查提交上创建 annotated 版本标签 → 从该标签精确构建 → 校验产物 → 发布。禁止使用移动分支、未打标签的提交构建 Release，禁止覆盖已发布标签。

| 维护线 | 源码 | 节点/包版本 | 运行时 |
| --- | --- | --- | --- |
| Forge 1.x | `stable/1.x` | `1.x`，标签 `v1.X.Y` | Forge 1.x / Dora 0.4.x |
| Forge 2.x | `main` | `2.x`，标签 `v2.X.Y` | Forge 2.x / Dora 1.x |

**旧版版本号统一：** `stable/1.x` 原为 0.x 的节点以 **1.0.0** 发布，保留 Forge 1.x / Dora 0.4.x 依赖与运行行为。已有 1.x 版本保留。节点/包主版本与 Forge 兼容线一致，不再接受 0.x 发布标签。

两条线均从 `main` 运行 **Build versioned release**。先将版本和锁文件修改通过 PR 合并至对应源码分支，再在已审查提交上创建未占用的 **annotated** 标签，标签必须匹配包元数据。禁止移动已有标签或复用已发布版本。工作流使用自身已审查的发布工具与精确标签源码，旧标签无需包含新发布脚本。

```bash
# 替换为已存在、已审查、未发布且与源码元数据一致的标签。
TAG=v1.X.Y
gh workflow run release.yml --ref main -f release_line=1.x -f tag="$TAG"
TAG=v2.X.Y
gh workflow run release.yml --ref main -f release_line=2.x -f tag="$TAG"
```

流水线校验标签类型、源码提交、分支归属、源码版本及锁定的 Forge/Dora 兼容性；构建源码归档及项目支持的 wheel/sdist，检查 Python 分发元数据与 SHA-256，并创建或附加至 **GitHub Release 草稿**。不覆盖已发布 Release 或产物；发布前检查全部构建结果与验收依据。该流程不发布节点包至 PyPI。

设置 `build_binaries=true` 复用已有 Ubuntu 20.04 二进制工作流，保留原架构、CLI 和归档校验。也可直接运行 `build-ubuntu20.yml`，传入 `ref`、`version`、`release_line`；`ref` 必须为 annotated 标签，不能为移动分支。仅在所有选定任务通过后附加二进制产物。

源码归档保留标签中的文件；外部 SDK/submodule、模型下载与现场配置仍是独立前置条件。依赖或 SDK 构建失败不能视为发布验收通过。构建成功不代表单节点或串联 `dora run`、真机、真实模型、长稳态或回滚验收通过；每条验收链必须包含相同兼容线的 `adapter-forge-gateway`。Forge 2.x 属于 **breaking change**，整个部署的 Forge 库、节点版本与 Dora 必须对齐；1.x 保留在维护分支。
