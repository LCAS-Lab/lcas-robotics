# lcas-robotics

Modular robotics research platform integrating ROS 2, NVIDIA Isaac ROS, MoveIt 2, robot hardware, simulation, perception, and advanced motion control.

**Status: M1.9 — unified mock functional regression baseline.** Native ARM64 and AMD64 both passed T001–T010. Physical MoveIt integration remains pending. See [M1.9 qualification](docs/QUALIFICATION_M1_9.md).

## Architecture

- Docker foundation: NVIDIA Isaac ROS 3.2 / ROS 2 Humble (native ARM64 and AMD64 candidate images qualified on the recorded hosts).
- Vendor underlay: independently cloned, pinned third-party ROS packages.
- LCAS overlay: laboratory-owned ROS packages, configurations, and experiments.

See [architecture](docs/ARCHITECTURE.md), [roadmap](docs/ROADMAP.md), and [Docker instructions](docker/README.md).

## First steps (Linux host)

```bash
git clone https://github.com/LCAS-Lab/lcas-robotics.git
cd lcas-robotics
make help
make check
make host-check
```

After reviewing the host report against NVIDIA's Isaac ROS 3.2 requirements, follow [host setup](docs/HOST_SETUP.md) to install missing system prerequisites and create the pinned host Python environment. The following commands assume those prerequisites are installed:

```bash
make setup-host
source ~/.venvs/lcas-tools/bin/activate
```

Activate the environment again in each new terminal before running source-fetch commands. Then run each step separately:

```bash
make fetch-isaac
make base
make image
make verify
make shell
```

These targets do not launch robot drivers or execute motion. The development shell has no external network by default. Qualify a new host or rebuilt candidate image before relying on it.

Later, `make fetch-vendor` retrieves the pinned AUBO source without building or launching it. No new Git submodules are used by this integration repository. Vendor-internal submodules remain governed by their upstream repositories.

Public repository: do not commit SDK binaries, credentials, private research, or raw experimental data. Review third-party licensing before redistribution. No project-wide license is selected at this stage.

## Functional regression

With the native integrated candidate image available, run `make test-list`
and `make test-all`. See [test organization and commands](tests/README.md).
The functional suite is mock-only; physical integration is not part of it.

## Independent AUBO baseline

See [AUBO baseline reproduction](baselines/aubo-humble-arm64/README.md). The December 2 image and the December 3 legacy driver qualification are distinct. The new standalone build uses a candidate tag and does not replace the original image. Run `make aubo-inspect` to check the historical image identity. For a fresh build, run `make fetch-vendor`, provide the checksum-verified SDK archive, then `make aubo-image` and `make aubo-verify`. No robot motion is performed by these targets.
