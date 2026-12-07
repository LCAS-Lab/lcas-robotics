#!/usr/bin/env bash
# Native, network-isolated numerical regression. No controllers are launched.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
case "$(uname -m)" in
    aarch64) ARCH=arm64 ;;
    x86_64) ARCH=amd64 ;;
    *) echo "Unsupported architecture" >&2; exit 2 ;;
esac

[[ $# -gt 0 ]] || exit 2
for id in "$@"; do
    case "$id" in
        T004|T005|T006|T007|T008) ;;
        *) echo "Unsupported test: $id" >&2; exit 2 ;;
    esac
done

IMAGE="$(docker image inspect "lcas-robotics:aubo-isaac-3.2-$ARCH-candidate" --format '{{.Id}}')"
mkdir -p "$ROOT/outputs/regression/$ARCH"
RUN_DIR="$(mktemp -d "$ROOT/outputs/regression/$ARCH/moveit.XXXXXXXX")"
{
    date -u
    git -C "$ROOT" rev-parse HEAD
    git -C "$ROOT" status --porcelain
    uname -a
    cat /etc/os-release
    echo "$IMAGE"
    echo "Selected tests: $*"
} > "$RUN_DIR/environment.log"

RC=0
docker run --rm -i \
    --network none \
    --cap-drop ALL \
    --security-opt no-new-privileges \
    --user "$(id -u):$(id -g)" \
    -e HOME=/tmp \
    -e ROS_HOME=/tmp/.ros \
    -e ROS_DOMAIN_ID=72 \
    -e ROS_LOCALHOST_ONLY=1 \
    -e CMAKE_BUILD_PARALLEL_LEVEL=4 \
    -v "$ROOT:/repo:ro" \
    -v "$RUN_DIR:/out" \
    --entrypoint /bin/bash \
    "$IMAGE" -s -- "$@" <<'CONTAINER' 2>&1 | tee "$RUN_DIR/console.log" || RC=$?
set -eo pipefail
test "$(ls /sys/class/net)" = "lo"
test "$ROS_LOCALHOST_ONLY" = "1"
test "$ROS_DOMAIN_ID" = "72"

source /opt/ros/humble/setup.bash
source /ws/install/local_setup.bash
WANTED=" $* "
FAILED=0
want() { [[ "$WANTED" == *" $1 "* ]]; }

echo "=== Clean MoveIt build ==="
cd /tmp
timeout 180s colcon --log-base /tmp/lcas-log build \
    --base-paths /repo/lcas_ws/src \
    --build-base /tmp/lcas-build \
    --install-base /tmp/lcas-install \
    --packages-select lcas_aubo_i10_moveit_config \
    2>&1 | tee /out/build.log
source /tmp/lcas-install/local_setup.bash

PKG=/repo/lcas_ws/src/lcas_aubo_i10_moveit_config
DESC="$(ros2 pkg prefix aubo_description)/share/aubo_description"
# The vendor Xacro may retain a physical plugin name. This description
# is used only by numerical RobotModel tests, never by a hardware manager.
xacro "$DESC/urdf/xacro/inc/aubo_ros2.xacro" \
    aubo_type:=aubo_i10 \
    use_fake_hardware:=true \
    fake_sensor_commands:=false \
    robot_ip:=127.0.0.1 \
    prefix:= > /out/robot.urdf
cp "$PKG/config/aubo_i10.srdf" /out/robot.srdf

python3 - <<'PY'
from pathlib import Path
import yaml

pkg = Path("/repo/lcas_ws/src/lcas_aubo_i10_moveit_config")
out = Path("/out")

def load(name):
    return yaml.safe_load((pkg / "config" / name).read_text())

def save(name, node, params):
    (out / name).write_text(yaml.safe_dump({
        node: {"ros__parameters": params}
    }))

save("ik-params.yaml", "lcas_ik_test", {
    "robot_description_kinematics": load("kinematics.yaml")
})
save("planning-params.yaml", "lcas_planning_test", {
    "ompl": load("ompl_planning.yaml"),
    "retime": False
})
save("totg-params.yaml", "lcas_planning_test", {
    "ompl": load("ompl_planning.yaml"),
    "robot_description_planning": load("joint_limits.yaml"),
    "retime": True,
    "trajectory_csv": "/out/trajectory.csv"
})
PY

run_test() {
    local ids="$1" log="$2" marker="$3" status=FAIL
    shift 3
    local start=$SECONDS
    if timeout 120s "$@" 2>&1 | tee "/out/$log" &&
       grep -Fq "$marker" "/out/$log"; then
        status=PASS
    else
        FAILED=1
    fi
    for id in $ids; do
        if want "$id"; then
            echo "LCAS_RESULT $id $status" | tee -a /out/results.txt
        fi
    done
    echo "Elapsed (shared executable): $((SECONDS - start)) s"
}

PACKAGE=lcas_aubo_i10_moveit_config
if want T004 || want T005; then
    run_test "T004 T005" model-collision.log "PASS: Robot model inspection completed." \
        ros2 run "$PACKAGE" inspect_model /out/robot.urdf /out/robot.srdf
fi
if want T006; then
    run_test T006 ik.log "PASS: Local FK-IK consistency regression" \
        ros2 run "$PACKAGE" test_ik /out/robot.urdf /out/robot.srdf \
        --ros-args --params-file /out/ik-params.yaml
fi
if want T007; then
    run_test T007 planning.log "PASS: OMPL geometric path regression" \
        ros2 run "$PACKAGE" test_planning /out/robot.urdf /out/robot.srdf \
        --ros-args --params-file /out/planning-params.yaml
fi
if want T008; then
    run_test T008 totg.log "PASS: TOTG trajectory regression" \
        ros2 run "$PACKAGE" test_planning /out/robot.urdf /out/robot.srdf \
        --ros-args --params-file /out/totg-params.yaml
    if [[ ! -s /out/trajectory.csv ]]; then
        echo "FAIL: Missing trajectory CSV" >&2
        FAILED=1
        sed -i 's/^LCAS_RESULT T008 PASS$/LCAS_RESULT T008 FAIL/' /out/results.txt
    fi
fi
exit "$FAILED"
CONTAINER

# An interrupted build or container must not silently omit required tests.
touch "$RUN_DIR/results.txt"
for id in "$@"; do
    if ! grep -Eq "^LCAS_RESULT $id (PASS|FAIL)$" "$RUN_DIR/results.txt"; then
        echo "LCAS_RESULT $id FAIL" >> "$RUN_DIR/results.txt"
        [[ "$RC" != 0 ]] || RC=1
    fi
done
if grep -Eq ' FAIL$' "$RUN_DIR/results.txt"; then
    [[ "$RC" != 0 ]] || RC=1
fi
echo "$RC" > "$RUN_DIR/exit-code.txt"
(
    cd "$RUN_DIR"
    find . -maxdepth 1 -type f ! -name SHA256SUMS \
        -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS
    sha256sum -c SHA256SUMS
)
echo "=== MoveIt regression summary ==="
cat "$RUN_DIR/results.txt"
echo "Exit code: $RC"
echo "Evidence: $RUN_DIR"
exit "$RC"
