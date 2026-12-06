#!/bin/sh
# Sourced by service/preview/preparation. Sets capture arguments in caller's $@.
CAMERA_MODE=${DRONE_CAMERA_MODE:-raw10}
if [ -r /oem/drone/camera_mode ]; then
    IFS= read -r CAMERA_MODE < /oem/drone/camera_mode || [ -n "$CAMERA_MODE" ]
fi
case "$CAMERA_MODE" in
    raw10) CAMERA_DEVICE=/dev/video0 ;;
    nv12) CAMERA_DEVICE=/dev/video12 ;;
    *) echo "Invalid camera mode: $CAMERA_MODE" >&2; exit 2 ;;
esac
set -- --device "$CAMERA_DEVICE" --pixel-format "$CAMERA_MODE" --policy-hz 70 --rc-hz 70
camera_intrinsics_file=/oem/drone/camera_intrinsics_${CAMERA_MODE}_800x424
camera_model_file=/oem/drone/camera_model_${CAMERA_MODE}_800x424
if [ -e "$camera_model_file" ]; then
    # The runtime validates version, capture mode, dimensions and bench stage.
    # A malformed candidate fails startup instead of falling back to old values.
    set -- "$@" --camera-model "$camera_model_file"
elif [ -r "$camera_intrinsics_file" ]; then
    IFS=' ' read -r camera_fx camera_fy camera_cx camera_cy camera_extra < "$camera_intrinsics_file" || true
    [ -n "$camera_fx" ] && [ -n "$camera_fy" ] && [ -n "$camera_cx" ] &&
        [ -n "$camera_cy" ] && [ -z "$camera_extra" ] || {
        echo 'camera_intrinsics must contain: fx fy cx cy (pixels, current mode)' >&2; exit 2;
    }
    set -- "$@" --fx "$camera_fx" --fy "$camera_fy" --cx "$camera_cx" --cy "$camera_cy"
fi
if [ "${DRONE_MISSION:-0}" = "1" ] || [ -e /oem/drone/mission_mode ]; then
    set -- "$@" --mission
    if [ -r /oem/drone/mission_mode ]; then
        IFS=' ' read -r mission_speed mission_low_bat _ < /oem/drone/mission_mode || true
        if [ -n "${mission_speed:-}" ]; then set -- "$@" --mission-speed "$mission_speed"; fi
        if [ -n "${mission_low_bat:-}" ]; then set -- "$@" --mission-low-battery "$mission_low_bat"; fi
    fi
fi
if [ -r /oem/drone/runtime_params ]; then
    while IFS='=' read -r param_k param_v; do
        case "$param_k" in
            ''|'#'*) continue ;;
            hold_altitude) [ -n "${param_v:-}" ] && set -- "$@" --hold-altitude "$param_v" ;;
            takeoff_altitude) [ -n "${param_v:-}" ] && set -- "$@" --mission-takeoff-alt "$param_v" ;;
            approach_speed) [ -n "${param_v:-}" ] && set -- "$@" --mission-speed "$param_v" ;;
            search_yaw_rate) [ -n "${param_v:-}" ] && set -- "$@" --mission-search-yaw "$param_v" ;;
            retreat_dist) [ -n "${param_v:-}" ] && set -- "$@" --mission-retreat-dist "$param_v" ;;
            retreat_speed) [ -n "${param_v:-}" ] && set -- "$@" --mission-retreat-speed "$param_v" ;;
            low_battery) [ -n "${param_v:-}" ] && set -- "$@" --mission-low-battery "$param_v" ;;
            impact_g) [ -n "${param_v:-}" ] && set -- "$@" --mission-impact-g "$param_v" ;;
            max_turtle) [ -n "${param_v:-}" ] && set -- "$@" --mission-max-turtle "$param_v" ;;
            use_s55_approach) [ "${param_v:-0}" = "1" ] && set -- "$@" --mission-use-s55 ;;
            target_color) [ -n "${param_v:-}" ] && set -- "$@" --target-color "$param_v" ;;
        esac
    done < /oem/drone/runtime_params
fi
