#!/usr/bin/env bash
# File: /home/nguyenan/mbrobot_ws/stop_nav.sh
# Purpose: Deep Cleanup and Safe Shutdown for Mobile Robot

# ==================================================
# Cấu hình biến môi trường
# ==================================================
WS="$HOME/mbrobot_ws"
PKG="mobile_robot"
LAUNCH_FILE="nav_v2.launch.py"
LOG_DIR="$WS/log_run"
RUN_ID="$(date +%Y%m%d_%H%M%S)"
LOG_FILE="$LOG_DIR/deep_stop_${RUN_ID}.log"

mkdir -p "$LOG_DIR"

# ==================================================
# Helper Functions
# ==================================================
log() {
    echo "$@" | tee -a "$LOG_FILE"
}

# Nạp môi trường ROS 2
if [ -f /opt/ros/foxy/setup.bash ]; then source /opt/ros/foxy/setup.bash; fi
if [ -f "$WS/install/setup.bash" ]; then source "$WS/install/setup.bash"; fi

kill_soft() {
    local pattern="$1"
    pkill -INT -f "$pattern" >/dev/null 2>&1 || true
}

kill_hard() {
    local pattern="$1"
    pkill -9 -f "$pattern" >/dev/null 2>&1 || true
}

publish_zero_velocity() {
    local topic="$1"
    local repeat="${2:-3}"
    if ! command -v ros2 >/dev/null 2>&1; then return 0; fi
    for _ in $(seq 1 "$repeat"); do
        timeout 0.8s ros2 topic pub --once "$topic" geometry_msgs/msg/Twist \
            "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" \
            >/dev/null 2>&1 || true
        sleep 0.1
    done
}

try_lifecycle_shutdown() {
    local node="$1"
    if timeout 0.8s ros2 node list 2>/dev/null | grep -qx "$node"; then
        log "[CLEANUP] Lifecycle shutdown: $node"
        timeout 2s ros2 lifecycle set "$node" shutdown >/dev/null 2>&1 || true
    fi
}

# ==================================================
# QUY TRÌNH DỌN DẸP CHI TIẾT (DEEP CLEANUP)
# ==================================================
log "=================================================="
log "STARTING DEEP SHUTDOWN PROCESS"
log "=================================================="

# 1. Gửi vận tốc 0 ngay lập tức để robot dừng lại
log "[1/9] Sending emergency zero velocity..."
publish_zero_velocity "/cmd_vel" 4

# 2. Dừng các node tạo lệnh di chuyển
log "[2/9] Stopping command generators (navigators, teleop)..."
kill_soft "navigator.py|checkpoint_navigator|checkpoint_cmd.py|checkpoint_command_sender|endurance_test.py|endurance_runner|robot_teleop.py|teleop_twist_keyboard"

# 3. Shutdown Lifecycle cho các node Nav2
log "[3/9] Shutting down Nav2 Lifecycle nodes..."
for node in /bt_navigator /controller_server /planner_server /recoveries_server /waypoint_follower /amcl /map_server; do
    try_lifecycle_shutdown "$node"
done

# 4. Gửi lại vận tốc 0 trước khi tắt launch
log "[4/9] Confirming zero velocity..."
publish_zero_velocity "/cmd_vel" 2

# 5. Tắt file launch chính và các node cảm biến
log "[5/9] Soft terminating main launch and sensor nodes..."
kill_soft "ros2 launch ${PKG} ${LAUNCH_FILE}"
kill_soft "bt_navigator|controller_server|planner_server|recoveries_server|waypoint_follower|lifecycle_manager"
kill_soft "map_server|amcl|ekf_node|ekf_filter_node|robot_localization"
kill_soft "sllidar_node|scan_to_scan_filter_chain|bno055|imu_reader"
kill_soft "jetson_sensor_bridge|ultrasonic_fusion_node|ultrasonic_node"
kill_soft "robot_state_publisher|joint_state_publisher"

sleep 1.0

# 6. Tắt wheel_odom_node cuối cùng sau khi gửi lệnh 0 cuối
log "[6/9] Stopping wheel_odom_node last..."
publish_zero_velocity "/cmd_vel" 2
kill_soft "wheel_odom_node"
sleep 0.5

# 7. Cưỡng ép tắt (Hard kill) toàn bộ tiến trình còn sót lại
log "[7/9] Force killing remaining robot processes..."
pkill -9 -f "ros2|nav2|sllidar|bno055|wheel_odom|robot_state_publisher" >/dev/null 2>&1 || true

# 8. Xóa file tạm của FastDDS/FastRTPS
log "[8/9] Cleaning FastDDS/FastRTPS shared memory..."
rm -rf /tmp/fastrtps_* /tmp/fastdds_* >/dev/null 2>&1 || true
rm -rf /dev/shm/fastrtps_* /dev/shm/fastdds_* >/dev/null 2>&1 || true

# 9. Tắt ROS 2 Daemon
log "[9/9] Stopping ROS 2 daemon..."
timeout 2s ros2 daemon stop >/dev/null 2>&1 || true

log "=================================================="
log "DEEP SHUTDOWN COMPLETE. SYSTEM IS CLEAN."
log "Log saved to: $LOG_FILE"
log "=================================================="