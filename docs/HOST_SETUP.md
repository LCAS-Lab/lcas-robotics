# Linux host setup

The host virtual environment manages repository retrieval and YAML manifests; it is not the ROS 2 or robot-control environment. Docker images have independent dependencies. Do not copy or commit the virtual environment.

## 1. System prerequisites

Use a normal user account on the Linux host. Install Git, GNU Make, Python 3, Git LFS and Docker if missing. Isaac ROS additionally needs NVIDIA Container Toolkit and a compatible host GPU/JetPack configuration. See [Docker instructions](../docker/README.md) and run `make host-check` before changing the host.

On the qualified Ubuntu 22.04 Jetson, Git, Make, Docker and Python 3 were already present. Only the following system packages were added:

```bash
sudo apt update
sudo apt install --no-install-recommends git-lfs python3-venv
```

No system-wide package upgrade is required by this procedure. Do not use sudo for the Python setup.

## 2. Create or reuse the host virtual environment

From the repository root:

```bash
make setup-host
source ~/.venvs/lcas-tools/bin/activate
```

The setup script creates the environment only if absent, installs the versions in [requirements-host.txt](../requirements-host.txt), and runs pip check. It can be rerun for the dedicated LCAS tools environment. It rejects root execution or an existing non-venv directory. It does not install system packages, update global Python packages, or build Docker images. Network access to the configured Python package index may be needed.

Equivalent manual steps:

```bash
python3 -m venv ~/.venvs/lcas-tools
source ~/.venvs/lcas-tools/bin/activate
python -m pip install -r requirements-host.txt
python -m pip check
```

The Make target cannot activate its parent shell. In each new terminal, run:

```bash
source ~/.venvs/lcas-tools/bin/activate
```

Run `deactivate` to return to the original shell environment.

## 3. Confirm the environment

```bash
which python3
which vcs
python3 --version
vcs --version
python3 -c 'import yaml; print(yaml.__version__)'
git lfs version
python -m pip check
```

Observed on the Jetson on December 4, 2026:

| Component | Observed version |
| --- | --- |
| Host OS | Ubuntu 22.04.5 LTS, ARM64 |
| Python | 3.10 |
| vcstool | 0.3.0 |
| PyYAML | 6.0.4 |
| Git LFS | 3.0.2 |

These Python package pins reflect the successful manual installation and source retrieval on Jetson. The new setup script is a convenience wrapper; fresh end-to-end execution is a separate verification step. Host apt packages and Python transitive dependencies are not fully locked.

## 4. Fetch pinned sources

With the virtual environment active, use `make fetch-isaac` and/or `make fetch-vendor`. These commands use the manifests under `manifests/`. The AUBO and Isaac ROS Docker workflows remain independent. See [AUBO baseline reproduction](../baselines/aubo-humble-arm64/README.md) for the SDK archive and build steps.

## 5. Jetson troubleshooting: missing GPU CDI device

Observed on Jetson AGX Orin with NVIDIA Container Toolkit 1.16.2 (December 4, 2026): `make verify` failed before the Isaac ROS container started with `failed to inject CDI devices: unresolvable CDI devices nvidia.com/gpu=all`.

Check the host configuration:

```bash
sudo nvidia-ctk cdi list
ls -la /etc/cdi /var/run/cdi
```

The affected host had `/etc/cdi/nvidia-pva.yaml` and `nvidia.com/pva=all`, but no GPU CDI specification. If `nvidia.com/gpu=all` is missing on this Jetson configuration, generate the GPU specification using the Isaac ROS 3.2 Jetson procedure (inspect any existing GPU specification before replacing it):

```bash
sudo nvidia-ctk cdi generate --mode=csv --output=/etc/cdi/nvidia.yaml
sudo nvidia-ctk cdi list
make verify
```

Confirm both `nvidia.com/gpu=all` and `nvidia.com/pva=all` are listed. Preserve the existing PVA specification. CDI is host configuration, not an image dependency; this is not a per-container setup step. No image rebuild or Docker reinstall was needed in this incident. The subsequent `make verify` passed ROS package discovery and CUDA initialization with one CUDA device. The CDI generation output was not retained in the reported evidence; the reason the GPU specification was originally absent is unknown.

Reference: [Isaac ROS 3.2 — Jetson VPI setup](https://nvidia-isaac-ros.github.io/v/release-3.2/getting_started/hardware_setup/compute/jetson_vpi.html).
