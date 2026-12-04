# Independent AUBO baseline

The December 2 image is preserved under its original tag. Its exact embedded revision cannot be established from Git inside the image because the source copy has no Git metadata. December 3 functional qualification used a separate legacy workspace (commit cc6158da0cd224f5bf6a5b96f0e9012e8d6ff371) on top of that environment. Do not equate the historical image ID with the qualified driver revision.

The [historical Dockerfile](Dockerfile.historical) is retained for provenance, not used for the new build. Its original build context is not fully identified. [Dockerfile.aubo](../../docker/Dockerfile.aubo) is an independent reconstruction candidate using the original ROS base reference, exact legacy source and description submodule, and a checksum-verified SDK archive. It builds only the four legacy packages, not the newer embedded controllers or planning packages. No Isaac ROS dependency.

## Native Jetson build

From the repository root with host tools activated:

```bash
make aubo-inspect  # optional on a new host with no historical image
make fetch-vendor
export AUBO_SDK_ARCHIVE="$HOME/Works/aubo-sdk-cache/aubo_sdk-0.24.1-rc.3-Linux_aarch64+318754d.zip"
make aubo-image
make aubo-verify
make aubo-test-mock
make aubo-shell
```

On a fresh machine obtain the same SDK from the authorized vendor distribution at https://download.aubo-robotics.cn/sdk/aubo_sdk-0.24.1-rc.3-Linux_aarch64+318754d.zip and check the SHA-256 in environment.yaml. Supply its path via AUBO_SDK_ARCHIVE. Do not upload SDK archives or built images to public GitHub. The temporary Docker context contains tracked driver source, pinned description submodule, and local SDK only. No existing driver checkout or historical image is overwritten. The new tag is lcas-aubo-baseline:humble-arm64-candidate. Rebuilding the candidate may replace the candidate tag only.

The base reference, SDK archive and source revisions are pinned; apt/rosdep versions are not locked. The candidate is not a bit-identical rebuild or a qualified replacement. Actual base availability, dependency resolution, build, package/ELF smoke checks, mock motion, and hardware regression remain separate gates. Verification and shell are network-isolated; neither launches a driver or issues robot commands.

See [qualification](QUALIFICATION.md) and [environment record](environment.yaml).

## Mock regression

`make aubo-test-mock` starts a fresh network-isolated candidate container with no robot devices or host networking. It generates a separate mock URDF, checks the live hardware class and interfaces, starts the two controllers, sends a 0.1 rad J1 mock action from the zero state, and checks the endpoint by joint name. It does not require ros2controlcli and does not modify vendor sources or the image. The automated wrapper requires its own Jetson execution before being marked passed. The legacy vendor fake-hardware argument does not select the mock plugin; the test explicitly replaces it. The test is not a physical dynamics or real-time test.
