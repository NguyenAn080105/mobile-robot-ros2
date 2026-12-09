#!/usr/bin/env bash
# File: /home/nguyennan/mbrobot_ws/create_desktop_shortcut.sh

WS="$HOME/mbrobot_ws"
DESKTOP_DIR="$HOME/Desktop"

# Cấp quyền thực thi cho các file bash
chmod +x "$WS/pre_check.sh"
chmod +x "$WS/start_nav.sh"
chmod +x "$WS/stop_nav.sh"

mkdir -p "$DESKTOP_DIR"

rm -f "$DESKTOP_DIR/pre_check.desktop"
rm -f "$DESKTOP_DIR/start_nav.desktop"
rm -f "$DESKTOP_DIR/stop_nav.desktop"

# ══════════════════════════════════════════════════════
# ICON 1 — PRE-CHECK
# ══════════════════════════════════════════════════════
cat > "$DESKTOP_DIR/pre_check.desktop" << EOF
[Desktop Entry]
Version=1.0
Type=Application
Name=1. Pre-Check
Comment=Check system status and dependencies before starting navigation
Exec=gnome-terminal --title="PRE-CHECK SYSTEM" -- bash -c "cd $WS && ./pre_check.sh; echo ''; read -r -p 'Press Enter to close terminal... '"
Icon=utilities-system-monitor
Terminal=false
Categories=RoboticsApplication;
StartupNotify=false
EOF

# ══════════════════════════════════════════════════════
# ICON 2 — START NAV
# ══════════════════════════════════════════════════════
cat > "$DESKTOP_DIR/start_nav.desktop" << EOF
[Desktop Entry]
Version=1.0
Type=Application
Name=2. Start Nav
Comment=Launch mobile_robot navigation
Exec=gnome-terminal --title="NAV RUNNING" -- bash -c "cd $WS && ./start_nav.sh; echo ''; read -r -p 'Navigation terminated. Press Enter to close... '"
Icon=media-playback-start
Terminal=false
Categories=RoboticsApplication;
StartupNotify=false
EOF

# ══════════════════════════════════════════════════════
# ICON 3 — STOP NAV
# ══════════════════════════════════════════════════════
cat > "$DESKTOP_DIR/stop_nav.desktop" << EOF
[Desktop Entry]
Version=1.0
Type=Application
Name=3. Stop Nav
Comment=Stop mobile_robot navigation immediately and clean up processes
Exec=gnome-terminal --title="STOP NAV" -- bash -c "cd $WS && ./stop_nav.sh; echo ''; read -r -p 'Cleanup finished. Press Enter to close... '"
Icon=media-playback-stop
Terminal=false
Categories=RoboticsApplication;
StartupNotify=false
EOF

# ── Cấp quyền + đánh dấu trusted ──────────────────────────────────────────
for f in "$DESKTOP_DIR/pre_check.desktop" "$DESKTOP_DIR/start_nav.desktop" "$DESKTOP_DIR/stop_nav.desktop"; do
    chmod +x "$f"
    if command -v gio >/dev/null 2>&1; then
        gio set "$f" metadata::trusted true 2>/dev/null && \
            echo "[OK] Trusted: $(basename $f)" || \
            echo "[WARN] gio failed: $(basename $f) — Right-click the icon -> select 'Allow Launching' for the first time"
    fi
done

echo ""
echo "[OK] Created Desktop Shortcuts:"
echo "     1. Pre-Check : $DESKTOP_DIR/pre_check.desktop"
echo "     2. Start Nav : $DESKTOP_DIR/start_nav.desktop"
echo "     3. Stop Nav  : $DESKTOP_DIR/stop_nav.desktop"