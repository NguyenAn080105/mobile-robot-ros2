#!/usr/bin/env bash
# =============================================================================
# File        : start_nav.sh
# Description : Main Navigation Launcher for Autonomous Mobile Robot
# Platform    : Jetson AGX Xavier | ROS 2 Foxy
# Package     : mobile_robot
# Author      : NguyenAn080105
# =============================================================================

# --- Configuration Variables ---
WS="$HOME/mbrobot_ws"
PKG="mobile_robot"
LAUNCH_FILE="nav_v2.launch.py"

# Navigation Parameters
FLOOR="e6"
USE_SIM_TIME="false"
TIMEOUT_AT_CHECKPOINT="30.0"
US_SERIAL_PORT="/dev/ttyUltrasonic"
US_BAUD_RATE="115200"

# Logging setup
LOG_DIR="$WS/log_run"
RUN_ID="$(date +%Y%m%d_%H%M%S)"
LOG_FILE="$LOG_DIR/start_nav_${RUN_ID}.log"

mkdir -p "$LOG_DIR"

# --- Helper Functions ---
log_info() {
    echo -e "\e[32m[INFO] [$(date +%H:%M:%S)]\e[0m $1" | tee -a "$LOG_FILE"
}

log_warn() {
    echo -e "\e[33m[WARN] [$(date +%H:%M:%S)]\e[0m $1" | tee -a "$LOG_FILE"
}

log_error() {
    echo -e "\e[31m[ERROR] [$(date +%H:%M:%S)]\e[0m $1" | tee -a "$LOG_FILE"
}

# --- Pre-Execution Validation ---
log_info "Initializing Navigation System..."

# 1. Check if Workspace exists
if [ ! -d "$WS" ]; then
    log_error "Workspace directory not found at $WS"
    exit 1
fi

# 2. Check if the Launch File exists in the share directory
# This ensures 'colcon build' was actually successful before
PKG_SHARE_PATH=$(ros2 pkg prefix $PKG --share 2>/dev/null || echo "")
if [ -z "$PKG_SHARE_PATH" ]; then
    log_error "Package '$PKG' not found. Ensure it is built and sourced."
    exit 1
fi

if [ ! -f "$PKG_SHARE_PATH/launch/$LAUNCH_FILE" ]; then
    log_error "Launch file '$LAUNCH_FILE' not found in $PKG_SHARE_PATH/launch/"
    exit 1
fi

# --- Summary ---
log_info "--------------------------------------------------"
log_info " NAVIGATION RUNNER DETAILS"
log_info "--------------------------------------------------"
log_info " Run ID          : $RUN_ID"
log_info " Target Floor    : $FLOOR"
log_info " Launch File     : $LAUNCH_FILE"
log_info " Simulation Time : $USE_SIM_TIME"
log_info " Serial Port     : $US_SERIAL_PORT ($US_BAUD_RATE bps)"
log_info " Log File        : $LOG_FILE"
log_info "--------------------------------------------------"

# --- Execution ---
log_info "Launching ROS 2 Navigation stack..."

# Compose the full launch command
LAUNCH_CMD=(
    ros2 launch "$PKG" "$LAUNCH_FILE"
    "floor:=$FLOOR"
    "use_sim_time:=$USE_SIM_TIME"
    "timeout_at_checkpoint:=$TIMEOUT_AT_CHECKPOINT"
    "us_serial_port:=$US_SERIAL_PORT"
    "us_baud_rate:=$US_BAUD_RATE"
)

# Run the command and redirect output to log file
"${LAUNCH_CMD[@]}" 2>&1 | tee -a "$LOG_FILE"

# --- Post-Execution ---
log_warn "Navigation process has terminated."