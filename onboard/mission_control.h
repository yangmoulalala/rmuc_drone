#ifndef DRONE_MISSION_CONTROL_H
#define DRONE_MISSION_CONTROL_H

#include "msp.h"
#include "mtf02.h"
#include "strike_estimator.h"
#include "vertical_estimator.h"

#include <stdint.h>

typedef enum {
    MISSION_IDLE = 0,
    MISSION_TAKEOFF = 1,          /* Rapid ballistic liftoff & pad step-off */
    MISSION_SEARCH = 2,           /* Autonomous corridor transit OR fast yaw lock */
    MISSION_APPROACH = 3,         /* 3D True-PN / ZEM-ZEV high-speed homing */
    MISSION_TERMINAL_RAM = 4,     /* Close-range (<0.48m) ESKF commit strike */
    MISSION_IMPACT_RECOVER = 5,   /* Fast 180ms post-impact bounce stabilization */
    MISSION_MISS_BRAKE = 6,       /* Brief brake after overshoot miss */
    MISSION_RETREAT = 7,          /* Target-centered standoff snap-back & re-punch */
    MISSION_GROUND_RECOVER = 8,
    MISSION_TURTLE_PREP = 9,
    MISSION_TURTLE_FLIP = 10,
    MISSION_TURTLE_SETTLE = 11,
    MISSION_LOW_BATTERY_LAND = 12,
    MISSION_LANDED_DONE = 13,
    MISSION_FAULT_DISARM = 14
} MissionState;

typedef enum {
    MISSION_ROUTE_AUTO = 0,       /* Auto-detect pad cliff -> corridor vs floor search */
    MISSION_ROUTE_CORRIDOR = 1,   /* Force pad right-bypass corridor transit */
    MISSION_ROUTE_FLOOR_SEARCH = 2/* Force local hover yaw search */
} MissionRouteMode;

typedef struct {
    float takeoff_altitude_m;
    float search_altitude_m;      /* 0 = auto (~0.90 m arena Z) */
    float aim_altitude_m;         /* 0 = auto track visual target Z; >=0.30 = explicit strike Z (default 1.06 m) */
    float min_attack_height_m;
    float approach_speed_m_s;     /* Strike closing speed (default 2.25 m/s) */
    float cruise_speed_m_s;       /* Midcourse corridor transit speed (default 2.95 m/s) */
    float ram_speed_m_s;
    float retreat_speed_m_s;
    float hit_retreat_dist_m;
    float miss_retreat_dist_m;
    float miss_retreat_alt_boost_m;
    float max_retreat_behind_origin_m;
    float search_yaw_rate_deg_s;
    float impact_fwd_decel_g;
    float impact_combo_fwd_g;
    float impact_combo_gyro_rad_s;
    float impact_total_fallback_g;
    float low_battery_volts;
    unsigned low_battery_confirm_ms;
    unsigned max_turtle_attempts;
    unsigned turtle_pulse_ms;
    float turtle_stick_deflection;
    int use_s55_approach;
    int route_mode;
} MissionConfig;

typedef struct {
    int present;
    int stable;
    int new_frame;
    int camera_fault;
    int lamp_pair;
    float uv[2];
    float range_m;
    float lamp_px;
} MissionVisionInput;

typedef struct {
    int rc_valid;
    int use_raw_sticks;
    uint16_t raw_semantic_rc[4];
    float action[4];
    uint8_t fc_mode;
    int bypass_vision_safety_box;
    MissionState state;
    const char *reason;
} MissionOutput;

typedef struct {
    MissionConfig cfg;
    MissionState state;
    const char *reason;
    uint64_t state_entered_ms;
    uint64_t last_step_ms;

    /* Core estimator (flow-drag odometry + 3D target tracker + 45ms predictor) */
    StrikeEstimator est;

    /* Vertical thrust controller state */
    float vertical_integral;
    float learned_hover_bias;
    int hover_bias_valid;
    float thrust_n;

    /* Mirrored telemetry fields for zero-breakage logger/WebUI/test compatibility */
    VerticalEstimator vertical;
    int vertical_initialized;
    float height_m;
    float height_target_m;
    float vertical_speed_m_s;
    float vel_fwd_m_s;
    float vel_left_m_s;
    float vis_vel_fwd_m_s;
    float vis_vel_left_m_s;
    float lateral_trim_m_s2;
    float search_trim_fwd_m_s2;
    float search_trim_left_m_s2;
    float drag_c1_est;
    int flow_valid;

    /* Mission progression & cyclic strike state */
    float yaw_target_deg;
    float approach_yaw_deg;
    float search_altitude_m;
    float search_hold_x_m;
    float search_hold_y_m;
    int search_anchor_set;
    int launched_via_takeoff;
    int midflight_relaunch;
    int seen_in_approach;
    float search_swept_deg;
    float ram_entry_dist_m;
    float ram_traveled_m;
    float retreat_target_dist_m;
    float retreat_traveled_m;
    float retreat_height_m;
    int last_impact_succeeded;
    unsigned impact_count;
    unsigned miss_count;
    unsigned attack_attempts;

    /* Crash recovery, CrashFlip turtle, & battery/fault landing */
    uint64_t ground_crash_since_ms;
    uint64_t ground_quiet_since_ms;
    uint64_t inverted_since_ms;
    uint64_t low_height_since_ms;
    uint64_t takeoff_tof_bad_since_ms;
    unsigned takeoff_failures;
    unsigned turtle_attempts;
    unsigned total_turtle_flips;
    int turtle_direction;
    int turtle_use_pitch;
    float turtle_entry_cos_tilt;
    uint64_t turtle_flip_started_ms;

    float battery_filtered_v;
    int battery_filter_init;
    uint64_t low_battery_since_ms;
    int low_battery_latched;
    int camera_fault_latched;
    uint64_t touchdown_since_ms;
    uint64_t land_range_bad_since_ms;
    uint64_t land_open_quiet_since_ms;
    float landing_hover_force_n;
    float landing_settle_force_n;
    int landed;
} MissionController;

void mission_config_default(MissionConfig *cfg);
void mission_reset(MissionController *mc, const MissionConfig *cfg);
const char *mission_state_name(MissionState state);
int mission_step(MissionController *mc, uint64_t now_ms,
                 const MspClient *msp, const Mtf02Sample *mtf,
                 unsigned mtf_alignment, float mtf_rotation_deg,
                 const MissionVisionInput *vision,
                 const float s55_action[4], int s55_valid,
                 MissionOutput *out);

#endif
