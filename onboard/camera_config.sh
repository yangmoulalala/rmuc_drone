#!/bin/sh
# Sourced by service/preview/preparation. Sets capture arguments in caller's $@.
CAMERA_MODE=${DRONE_CAMERA_MODE:-raw10}
if [ -s /oem/drone/camera_mode ]; then
    IFS= read -r CAMERA_MODE < /oem/drone/camera_mode || [ -n "$CAMERA_MODE" ]
fi
CAMERA_MODE=${CAMERA_MODE:-raw10}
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
if [ -r /oem/drone/runtime_params ]; then
    while IFS='=' read -r param_k param_v; do
        case "$param_k" in
            ''|'#'*) continue ;;
            mission_enabled) [ "${param_v:-0}" = "1" ] && set -- "$@" --mission ;;
            hold_altitude) [ -n "${param_v:-}" ] && set -- "$@" --hold-altitude "$param_v" ;;
            takeoff_altitude) [ -n "${param_v:-}" ] && set -- "$@" --mission-takeoff-alt "$param_v" ;;
            aim_altitude) [ -n "${param_v:-}" ] && set -- "$@" --mission-aim-alt "$param_v" ;;
            approach_speed) [ -n "${param_v:-}" ] && set -- "$@" --mission-speed "$param_v" ;;
            strike_speed_m_s) [ -n "${param_v:-}" ] && set -- "$@" --strike-speed "$param_v" ;;
            cruise_speed_m_s) [ -n "${param_v:-}" ] && set -- "$@" --cruise-speed "$param_v" ;;
            mission_profile) [ -n "${param_v:-}" ] && set -- "$@" --mission-profile "$param_v" ;;
            route_waypoints) [ -n "${param_v:-}" ] && set -- "$@" --waypoints "$param_v" ;;
            search_yaw_rate) [ -n "${param_v:-}" ] && set -- "$@" --mission-search-yaw "$param_v" ;;
            retreat_dist) [ -n "${param_v:-}" ] && set -- "$@" --mission-retreat-dist "$param_v" ;;
            retreat_speed) [ -n "${param_v:-}" ] && set -- "$@" --mission-retreat-speed "$param_v" ;;
            low_battery) [ -n "${param_v:-}" ] && set -- "$@" --mission-low-battery "$param_v" ;;
            impact_g) [ -n "${param_v:-}" ] && set -- "$@" --mission-impact-g "$param_v" ;;
            max_turtle) [ -n "${param_v:-}" ] && set -- "$@" --mission-max-turtle "$param_v" ;;
            use_s55_approach) [ "${param_v:-0}" = "1" ] && set -- "$@" --mission-use-s55 ;;
            route_mode) [ -n "${param_v:-}" ] && set -- "$@" --mission-route "$param_v" ;;
            flight_test_level) [ -n "${param_v:-}" ] && set -- "$@" --flight-test-level "$param_v" ;;
            restrike_style) [ -n "${param_v:-}" ] && set -- "$@" --restrike-style "$param_v" ;;
            target_color) [ -n "${param_v:-}" ] && set -- "$@" --target-color "$param_v" ;;
        esac
    done < /oem/drone/runtime_params
fi
if [ -r /oem/drone/mtf_calib ]; then
    while IFS='=' read -r mtf_k mtf_v; do
        case "$mtf_k" in
            ''|'#'*) continue ;;
            mtf_alignment) [ -n "${mtf_v:-}" ] && set -- "$@" --mtf-alignment "$mtf_v" ;;
            mtf_rotation_deg) [ -n "${mtf_v:-}" ] && set -- "$@" --mtf-rotation-deg "$mtf_v" ;;
            mtf_flow_scale) [ -n "${mtf_v:-}" ] && set -- "$@" --mtf-flow-scale "$mtf_v" ;;
            mtf_flow_scale_x) [ -n "${mtf_v:-}" ] && set -- "$@" --mtf-flow-scale-x "$mtf_v" ;;
            mtf_flow_scale_y) [ -n "${mtf_v:-}" ] && set -- "$@" --mtf-flow-scale-y "$mtf_v" ;;
            mtf_flow_delay_ms) [ -n "${mtf_v:-}" ] && set -- "$@" --mtf-flow-delay-ms "$mtf_v" ;;
        esac
    done < /oem/drone/mtf_calib
fi
