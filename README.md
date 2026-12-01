# Forge Controls

[English](README.md) | [简体中文](README_zh.md)

## Node interfaces and wiring

Translate trajectory or gripper goals into joint commands. Both controllers consume measured state and return feedback and a terminal result to the goal sender.

| Entry point | Inputs | Outputs | Typical upstream | Typical downstream |
| --- | --- | --- | --- | --- |
| `forge-joint-trajectory-controller` | `tick`, `joint_state`, `trajectory_goal`, `trajectory_cancel` | `joint_command`, `trajectory_feedback`, `trajectory_result` | planner / robot | robot / planner |
| `forge-gripper-action-controller` | `tick`, `joint_state`, `gripper_goal`, `gripper_cancel` | `joint_command`, `gripper_feedback`, `gripper_result` | policy / robot | robot / policy |

Declared commands · [pyproject.toml](packages/gripper_action_controller/pyproject.toml) (`forge-gripper-action-controller`) · [pyproject.toml](packages/joint_trajectory_controller/pyproject.toml) (`forge-joint-trajectory-controller`)

Port definitions · [controller.py](packages/gripper_action_controller/src/forge_gripper_action_controller/controller.py) · [node.py](packages/gripper_action_controller/src/forge_gripper_action_controller/node.py) · [controller.py](packages/joint_trajectory_controller/src/forge_joint_trajectory_controller/controller.py) · [node.py](packages/joint_trajectory_controller/src/forge_joint_trajectory_controller/node.py)

Example connections

- [examples/joint_trajectory_controller/dataflow.smoke.yaml](examples/joint_trajectory_controller/dataflow.smoke.yaml) — `trajectory_action_client/trajectory_goal` → `joint_trajectory_controller/trajectory_goal` · `joint_trajectory_controller/joint_command` → `trajectory_action_client/joint_command`

[Gripper controller wiring in the FR3 example](https://github.com/PhyAgentOS/adapter-franka-fr3/blob/764d8c71a597da6b7a695d7ccce03359ebffc985/examples/03_workflows/paos_move_arm_by_ee/skill/profiles/franka_fake/dataflow.yaml)

### Endpoints and Tool bindings

This node has no Forge ToolEndpoint registration. Its Dora ports are the integration surface.

### Version lines

| Branch | Runtime family | Source for this line |
| --- | --- | --- |
| `main` | Forge 2.x | [pyproject.toml](packages/joint_trajectory_controller/pyproject.toml) · [interface](packages/gripper_action_controller/src/forge_gripper_action_controller/node.py) |
| `stable/1.x` | Forge 1.x | [pyproject.toml](https://github.com/PhyAgentOS/operator-controls/blob/16a30dfe22d931edeef2612d16a9a051d6d63b4e/packages/joint_trajectory_controller/pyproject.toml) · [interface](https://github.com/PhyAgentOS/operator-controls/blob/16a30dfe22d931edeef2612d16a9a051d6d63b4e/packages/gripper_action_controller/src/forge_gripper_action_controller/node.py) |

The default branch has configurable braking thresholds and consecutive stopped frames for cancellation. Use the controller implementation for the deployed branch when interpreting a cancel result.

## BREAKING CHANGE: Forge 2.x / Dora 1.x migration

This migration from Forge 1.x / Dora 0.4.x requires coordinated deployment. Align the Forge packages, Dora CLI/coordinator/daemon, this node and its peer nodes before connecting a dataflow; replacing only one node in a Forge 1.x deployment is unsupported. Rebuild and redeploy executable artifacts with the matching environment. Keep `stable/1.x` for deployments that still use the previous stack.

The validated Python baseline is `forge-msgs==2.1.0`, `Pillow==13.0.0`, `forge-common==2.1.0`, the applicable `forge-robot` / `forge-policy` / `forge-kinematics` / `forge-tool` packages at `2.0.0`, and `dora-rs==1.0.1`. Respect this repository's Python and SDK platform requirements. Forge package families have independent versions. Rust nodes retain the published `forge_msgs` crate `2.0.0` with Dora `1.0.1`; Python Msgs `2.1.0` does not require a nonexistent Rust `2.1.0` release. The `forge_msgs.v1` message namespace remains unchanged.

This notice describes the deployment break from the previous stack; it does not declare hardware, real-model or sustained-run acceptance complete. See [this round's verification report](migration/msgs-2.1.0-report.json) for actual tests and outstanding gates.

Reusable motion execution and control capabilities for Forge/Dora robotics dataflows.

The workspace provides lightweight motion controllers that consume Dora action payloads from
`forge_msgs`, monitor fresh `JointState` feedback, and emit position-mode `JointCommand`
references.

Packages:

- `packages/gripper_action_controller`: position-only single-joint gripper action controller.
- `packages/joint_trajectory_controller`: position-mode trajectory controller for fixed joint groups.

Each package separates a deterministic controller core from its thin Dora transport adapter and
includes focused unit and fake-plant tests.

This workspace does not provide hard real-time motor control. Hardware firmware remains
responsible for the low-level servo loop.

## Standalone executables

Run `scripts/build_pyinstaller.sh` from any directory to build these single-file artifacts:

- `dist/gripper_action_controller`
- `dist/joint_trajectory_controller`
- `dist/fake_joint_plant`

The build uses an isolated Python 3.12 environment and verifies each executable's help command.
It also checks that missing or invalid required arguments produce argparse exit code 2.

## License

[Apache License 2.0](LICENSE). Runtime dependencies are not distributed with
this source repository and retain their respective licenses; see
[NOTICE](NOTICE) and [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
Review the complete bundled artifact before publishing standalone executables.

## Forge 2.x migration

This branch prepares node version `2.0.0` for Dora 1.x, frozen to Dora `1.0.1` for migration validation. It uses the official Forge 2.x distributions; Common is at least `2.1.0`. Regenerated locks and all executable entrypoints are part of the change.

Every change report must list repository, changes and test evidence, including per-node `dora run` records and a chained test containing `adapter-forge-gateway`. Unavailable hardware/model checks remain pending. Source PRs do not publish stable releases or synchronize GitLab; synchronization follows full acceptance.

## Versioned releases

**Mandatory tag-first release rule:** merge the version/lock change, create an annotated version tag on that reviewed commit, build that exact tag, validate the artifacts, then publish. Moving branch names, untagged commit IDs and replacement of published tags are not release inputs.

| Release line | Source | Node/package version | Runtime |
| --- | --- | --- | --- |
| Forge 1.x | `stable/1.x` | `1.x`, tag `v1.X.Y` | Forge 1.x / Dora 0.4.x |
| Forge 2.x | `main` | `2.x`, tag `v2.X.Y` | Forge 2.x / Dora 1.x |

**Legacy normalization:** nodes previously at 0.x on `stable/1.x` release as **1.0.0**, retaining Forge 1.x / Dora 0.4.x dependencies and runtime behavior. Existing 1.x package versions are retained. Node/package majors now follow the Forge compatibility line; a 0.x tag is rejected.

Run **Build versioned release** from `main` for either line. First merge the version/lock changes into the selected source branch, then create an unused **annotated** tag on that reviewed commit. The tag must match package metadata. Never move existing tags or reuse a published version. Dispatch uses the workflow's reviewed tooling with the exact tagged source, so legacy tags need not contain the new release helper.

```bash
# Replace with an existing, reviewed and unpublished tag matching source metadata.
TAG=v1.X.Y
gh workflow run release.yml --ref main -f release_line=1.x -f tag="$TAG"
TAG=v2.X.Y
gh workflow run release.yml --ref main -f release_line=2.x -f tag="$TAG"
```

The workflow verifies tag type, source commit, branch ancestry, source version and locked Forge/Dora compatibility. It builds source archives and wheel/sdist where supported, checks Python distribution metadata and SHA-256, and creates or attaches to a **draft GitHub Release**. Published releases/assets are not overwritten; review all build results and acceptance evidence before publishing. This workflow does not publish node packages to PyPI.

Set `build_binaries=true` to call the existing Ubuntu 20.04 binary workflow; its existing architecture, CLI and archive checks remain in force. You can also run `build-ubuntu20.yml` directly with `ref`, `version` and `release_line`; `ref` must be an annotated tag, not a moving branch. Binary artifacts are attached only after all selected jobs succeed.

The source archive preserves the tagged tree; external SDKs/submodules, model downloads and site configuration remain separate prerequisites. A dependency or SDK build failure is not successful release acceptance. Build success does not establish single-node or Gateway-chain `dora run`, hardware, real-model, sustained-run or rollback acceptance. Every acceptance chain must include `adapter-forge-gateway` from the same compatibility line. Forge 2.x is a **breaking change**: align Forge libraries, node versions and Dora across the entire deployment; keep 1.x on its maintenance branch.
