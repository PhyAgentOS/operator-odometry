# LiDAR-inertial odometry

[English](README.md) | [简体中文](README_zh.md)

## Node interfaces and wiring

Estimate motion from LiDAR and IMU measurements. Consumers can select the odometry pose or the transformed base pose.

| Entry point | Inputs | Outputs | Typical upstream | Typical downstream |
| --- | --- | --- | --- | --- |
| `odometry` | `tick`, `finish`, `policy_command`, `point_cloud`, `imu` | `status`, `odometry_pose`, `base_pose` | sensor / caller | estimation / caller |

Declared commands · [pyproject.toml](pyproject.toml) (`odometry`)

Port definitions · [interfaces.md](docs/interfaces.md) · [frames_node.py](src/odometry/frames_node.py) · [node.py](src/odometry/node.py)

Example connections

- [examples/dataflow.yaml](examples/dataflow.yaml) — `caller/policy_command` → `odometry/policy_command`

### Endpoints and Tool bindings

This node has no Forge ToolEndpoint registration. Its Dora ports are the integration surface.

### Version lines

| Branch | Runtime family | Source for this line |
| --- | --- | --- |
| `main` | Forge 2.x | [pyproject.toml](pyproject.toml) · [interface](src/odometry/node.py) |

## BREAKING CHANGE: Forge 2.x / Dora 1.x migration

Deploy matching Forge packages, Dora CLI/coordinator/daemon and all connected peer nodes together. Rebuild executable artifacts for that environment; replacing a single node in a Forge 1.x / Dora 0.4.x graph is unsupported.

The locked Python baseline is `forge-msgs==2.1.0`, `forge-common==2.1.0`, `Pillow==13.0.0` and `dora-rs==1.0.1`. Forge package families version independently; the `forge_msgs.v1` message namespace is unchanged.

Version `2.0.0` aligns the Node major with the Forge compatibility line. Earlier published `0.x` Forge 2 artifacts remain immutable; this version alignment does not change their runtime algorithms or message interfaces. The deployment break described here is from Forge 1 / Dora 0.4, not from those earlier Forge 2 artifacts. Retain the previous matching artifact and lock set for rollback. This repository does not currently provide a `stable/1.x` maintenance branch or a Forge 1 release workflow.

Source checks, binary builds and simulation checks are separate acceptance stages. Hardware, sustained-run and rollback acceptance must be established for the intended deployment; a version declaration does not establish them.

Converts Forge point cloud and IMU streams into FAST-LIO inputs and publishes continuous odometry. Optional planar frames and scan projection are caller-configured.

## Node, Endpoint and Tool API

| Item | Implementation |
| --- | --- |
| Production Nodes | 1: `odometry`; source `odometry.main:main`; packaged `odometry/odometry` |
| Auxiliary programs | `--version`, `--check-config` and `--check-runtime` are offline CLI modes, not additional Nodes |
| Tool support | Data-plane only; no ToolEndpoint provider or caller |
| Endpoints / operations | 0 / 0; Dora policy messages are not ToolEndpoint operations |
| Direct HTTP Tool API | 0; an external policy and Gateway own caller-facing Tools |
| Gateway Tools | No fixed Tool IDs in this repository; bindings belong to the consuming Skill |

Message inputs, outputs, units and lifecycle: [interface contract](docs/interfaces.md). Source: [entrypoint](src/odometry/main.py), [handler](src/odometry/node.py). Deployment examples: [dataflow](examples/dataflow.yaml), [configuration](config/). The runtime and release sections specify dependency locks, artifact layout and source provenance.

## Runtime

- Node `2.0.0`, Forge 2, Dora CLI/Python bindings 1.0.1, Forge Msgs/Common 2.1.0; exact build dependencies are in `uv.lock`.
- Ubuntu 24.04 x86_64, Python 3.12 ABI, external ROS 2 Jazzy and required algorithm/message overlays.
- Source the ROS/overlay setup before launch. `odometry --check-runtime` validates imports and generated wire types without opening hardware.
- The `directory_tar_gz` artifact contains the complete `odometry/` runtime; execute `odometry/odometry`. Do not move its executable away from its libraries.
- Forge 1 artifacts remain immutable. Upgrade the binary, Dora and message peers together; changing only the external CLI does not migrate a frozen Node.

## Behavior

Explicit use_sim_time enables a monotonic nanosecond clock input and ROS /clock publication. Optional primary-origin scan projection preserves physical ray origins and requires labeled simulation streams; multi-origin and primary-only modes are mutually exclusive.

Optional capabilities remain disabled when unconfigured. The Node owns only its own child processes; it does not modify vendor projects or control unrelated applications. Snapshots are observations, not a control API; consumers must verify freshness.

`use_sim_time: true` explicitly selects simulation time; the default remains host ROS time. Snapshot writes use an owned same-directory temporary file and atomic replacement. A dedicated worker retains only the latest pending scan and odometry observation, so filesystem stalls do not block sensor forwarding or ROS callbacks. The receive timestamp is fixed before queuing; delayed or failed writes remain stale to consumers. Writer failures and bounded shutdown timeouts are reported on stderr.

## Development and packaging

```bash
uv sync --frozen --group dev --group build
uv run --frozen pytest -q
uv run --frozen ruff check .
source /opt/ros/jazzy/setup.bash
# Source required algorithm/message overlays for this deployment.
BUILD_PYTHON=.venv/bin/python bash scripts/build_pyinstaller.sh
```

Interfaces: [docs/interfaces.md](docs/interfaces.md). Configuration examples are in `config/`; deployment-specific paths and topics must be supplied by the caller. See `THIRD_PARTY_NOTICES.md` for sources and redistribution notices.

## Versioned releases

Contribute through a personal fork and a PR to `main`. After merging, create a new annotated `v2.X.Y` tag matching `pyproject.toml` and dispatch **Build versioned release** with `release_line=2.x` and that tag. This workflow accepts only stable `v2.X.Y` tags; other major versions and prerelease tags are rejected. The workflow validates source identity, the Forge/Dora line, locked dependencies, tests and lint, then builds on Ubuntu 24.04 with ROS 2 Jazzy and checks the real frozen entrypoint. It attaches the runtime archive, SHA256 and source metadata to a Draft Release. Review and publish that draft before separately registering the Node in the resource platform.

Archive names use `<entrypoint>-v<version>-ubuntu24.04-x86_64-ros2-jazzy.tar.gz`. Existing releases/assets are never overwritten; changed bytes require a new version. ROS and algorithm backends remain external. Build-time Livox validation compiles only digest-checked official wire definitions and never starts a sensor driver. CI/import tests and simulation do not establish physical hardware acceptance.
