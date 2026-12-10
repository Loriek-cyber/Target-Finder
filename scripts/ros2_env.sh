#!/usr/bin/env bash
# Carica l'ambiente ROS 2 Dashing + overlay del workspace Tesi (ros2_ws)

export TESI_ROOT="/home/loriek/Project/Universita/Tesi"
export ROS2_DASHING_SETUP="/home/loriek/App/ros2/ros2_dashing/install/setup.bash"
export TESI_ROS2_WS_SETUP="$TESI_ROOT/ros2_ws/install/setup.bash"

if [[ -f "$ROS2_DASHING_SETUP" ]]; then
    # shellcheck disable=SC1090
    source "$ROS2_DASHING_SETUP"
else
    echo "[ATTENZIONE] ROS 2 Dashing setup non trovato in $ROS2_DASHING_SETUP" >&2
fi

if [[ -f "$TESI_ROS2_WS_SETUP" ]]; then
    # shellcheck disable=SC1090
    source "$TESI_ROS2_WS_SETUP"
fi

# Necessary on Wayland (COSMIC/KDE) so RViz2 renders via XWayland cleanly
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}"
