#!/usr/bin/env bash
# Headless Servo qualification; mock hardware only.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
case "$(uname -m)" in
    aarch64) ARCH=arm64 ;;
    x86_64) ARCH=amd64 ;;
    *) echo "Unsupported architecture" >&2; exit 2 ;;
esac
[[ "$*" == "T009 T010" ]] || { echo "Expected T009 T010" >&2; exit 2; }
IMAGE="$(docker image inspect "lcas-robotics:aubo-isaac-3.2-$ARCH-candidate" --format '{{.Id}}')"
mkdir -p "$ROOT/outputs/regression/$ARCH"
RUN_DIR="$(mktemp -d "$ROOT/outputs/regression/$ARCH/servo.XXXXXXXX")"
{
    date -u
    git -C "$ROOT" rev-parse HEAD
    git -C "$ROOT" status --porcelain
    uname -a
    cat /etc/os-release
    echo "$IMAGE"
} > "$RUN_DIR/environment.log"
RC=0
docker run --rm -i \
    --network none \
    --cap-drop ALL \
    --security-opt no-new-privileges \
    --user "$(id -u):$(id -g)" \
    -e HOME=/tmp -e ROS_HOME=/tmp/.ros \
    -e ROS_DOMAIN_ID=72 -e ROS_LOCALHOST_ONLY=1 \
    -e PYTHONUNBUFFERED=1 -e CMAKE_BUILD_PARALLEL_LEVEL=4 \
    -v "$ROOT:/repo:ro" -v "$RUN_DIR:/out" \
    --entrypoint /bin/bash "$IMAGE" -s <<'CONTAINER' 2>&1 | tee "$RUN_DIR/console.log" || RC=$?
set -eo pipefail
test "$(ls /sys/class/net)" = "lo"
test "$ROS_LOCALHOST_ONLY" = "1"
test "$ROS_DOMAIN_ID" = "72"
source /opt/ros/humble/setup.bash
source /ws/install/local_setup.bash
cd /tmp
timeout 180s colcon --log-base /tmp/lcas-log build \
    --base-paths /repo/lcas_ws/src \
    --build-base /tmp/lcas-build --install-base /tmp/lcas-install \
    --packages-select lcas_aubo_i10_moveit_config 2>&1 | tee /out/build.log
source /tmp/lcas-install/local_setup.bash

ros2 launch lcas_aubo_i10_moveit_config servo_demo.launch.py rviz:=false > /out/launch.log 2>&1 &
LAUNCH_PID=$!
cleanup() {
    kill -INT "$LAUNCH_PID" 2>/dev/null || true
    for i in $(seq 1 20); do
        kill -0 "$LAUNCH_PID" 2>/dev/null || break
        sleep 0.5
    done
    kill -TERM "$LAUNCH_PID" 2>/dev/null || true
}
trap cleanup EXIT
READY=0
for i in $(seq 1 90); do
    kill -0 "$LAUNCH_PID" 2>/dev/null || { cat /out/launch.log; exit 1; }
    if grep -Fq "LCAS FAILURE:" /out/launch.log; then
        cat /out/launch.log
        exit 1
    fi
    if grep -Fq "LCAS PASS: Mock readiness verification" /out/launch.log; then
        READY=1
        break
    fi
    sleep 1
done
test "$READY" -eq 1
grep -Fq "PASS: Active GenericSystem hardware" /out/launch.log
grep -Fq "PASS: Network and ROS isolation" /out/launch.log
grep -Fq "PASS: Controller update rate = 200 Hz" /out/launch.log
timeout 35s python3 - <<'PY' 2>&1 | tee /out/services.log
import rclpy
from std_srvs.srv import Trigger
rclpy.init()
node = rclpy.create_node("lcas_servo_service_check")
try:
    for name in ("start_servo", "stop_servo"):
        client = node.create_client(Trigger, "/servo_node/" + name)
        if not client.wait_for_service(timeout_sec=15):
            raise RuntimeError(name + " unavailable")
        print("PASS: Service available:", name)
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
kill -0 "$LAUNCH_PID"
! grep -Fq "LCAS FAILURE:" /out/launch.log || exit 1
echo "LCAS_RESULT T009 PASS" | tee -a /out/results.txt

# The original demo is preserved byte-for-byte; assertions must stay enabled.
unset PYTHONOPTIMIZE
timeout 60s python3 /repo/tests/servo/joint_demo.py 2>&1 | tee /out/joint-jog.log
kill -0 "$LAUNCH_PID"
grep -Fq "PASS: RViz joint motion demonstration" /out/joint-jog.log
grep -Fq "Servo stop: True" /out/joint-jog.log
! grep -Fq "LCAS FAILURE:" /out/launch.log || exit 1
echo "LCAS_RESULT T010 PASS" | tee -a /out/results.txt
CONTAINER

touch "$RUN_DIR/results.txt"
for id in T009 T010; do
    if ! grep -Eq "^LCAS_RESULT $id (PASS|FAIL)$" "$RUN_DIR/results.txt"; then
        echo "LCAS_RESULT $id FAIL" >> "$RUN_DIR/results.txt"
        [[ "$RC" != 0 ]] || RC=1
    fi
done
if [[ -f "$RUN_DIR/launch.log" ]] && grep -Fq "LCAS FAILURE:" "$RUN_DIR/launch.log"; then
    RC=1
    sed -i 's/ PASS$/ FAIL/' "$RUN_DIR/results.txt"
fi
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
echo "=== Servo regression summary ==="
cat "$RUN_DIR/results.txt"
echo "Exit code: $RC"
echo "Evidence: $RUN_DIR"
exit "$RC"
