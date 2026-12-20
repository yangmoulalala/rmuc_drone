#ifndef DRONE_AUTOPILOT_CORE_H
#define DRONE_AUTOPILOT_CORE_H

#include "flight_safety.h"
#include "msp.h"
#include "mtf02.h"
#include "target_eskf.h"
#include "vision.h"

#include <stdint.h>

#define AUTOPILOT_MAX_WAYPOINTS 8

typedef enum {
    AP_PROFILE_LOCAL_FLOOR = 0,
    AP_PROFILE_SAME_SIDE_PAD1 = 1,
    AP_PROFILE_CROSS_ARENA_PAD2 = 2,
    AP_PROFILE_CROSS_ARENA_20M = 3
} AutopilotMissionProfile;

typedef enum {
    AP_TARGET_BASE = 0,
    AP_TARGET_OUTPOST = 1
} AutopilotTargetMode;

typedef enum {
    AP_IDLE = 0,
    AP_PREFLIGHT_CALIB = 1,
    AP_TAKEOFF_CLIMB = 2,
    AP_TRANSIT_CORRIDOR = 3,
    AP_LONG_RANGE_FUNNEL = 4,
    AP_STANDOFF_ALIGN = 5,
    AP_COMMIT_STRIKE = 6,
    AP_TERMINAL_BALLISTIC = 7,
    AP_IMPACT_ARREST = 8,
    AP_RETREAT_RESET = 9,
    AP_GROUND_TURTLE = 10,
    AP_LOW_BAT_LAND = 11,
    AP_LANDED_DONE = 12,
    AP_FAULT_DISARM = 13
} AutopilotState;

typedef struct {
    float x_m;        /* Forward distance relative to launch heading (m) */
    float y_m;        /* Left distance relative to launch heading (m) */
    float z_arena_m;  /* Target arena cruise altitude (m) */
    float tol_m;      /* Waypoint arrival switching radius (m) */
} MissionWaypoint;

typedef struct {
    AutopilotMissionProfile profile;
    float takeoff_altitude_m;      /* Safe initial climb above launch surface (default 0.40 m) */
    float aim_altitude_m;          /* Nominal Base armor Z (default 1.06 m, 0=pure visual) */
    float cruise_speed_m_s;        /* Cross-arena corridor cruise speed (1.2..3.5, default 2.6 m/s) */
    float strike_speed_m_s;        /* User-configurable target strike speed (1.0..3.2, default 2.0 m/s) */
    float retreat_speed_m_s;       /* Post-impact retreat speed (default 1.4 m/s) */
    float min_clearance_agl_m;     /* Hard anti-collision minimum AGL clearance (default 0.45 m) */
    float impact_fwd_decel_g;      /* Forward impact deceleration threshold (default 1.0 g) */
    float low_battery_volts;       /* Low-battery landing threshold (default 2.80 V) */
    unsigned max_turtle_attempts;  /* Max CrashFlip self-righting attempts (default 3) */
    int target_color;              /* 0=red, 1=blue */
    int target_mode;               /* AP_TARGET_BASE=0, AP_TARGET_OUTPOST=1 */
    unsigned waypoint_count;
    MissionWaypoint waypoints[AUTOPILOT_MAX_WAYPOINTS];
} AutopilotConfig;

typedef struct {
    int human_arm;
    int human_override;
    int fc_armed;
    int fc_crashflip;
    int interlock_ok;
    int camera_fault;
    unsigned mtf_alignment;
    float mtf_rotation_deg;
    const MspClient *msp;
    const Mtf02Sample *mtf;
    const TargetMeasurement *vision;
} AutopilotInput;

typedef struct {
    int rc_valid;
    int use_raw_sticks;
    uint16_t raw_semantic_rc[4];
    float action[4];
    uint8_t fc_mode;
    AutopilotState state;
    const char *reason;

    /* Rich telemetry */
    float d_standoff_m;
    int speed_capped_by_tw;
    float impact_speed_est_m_s;
    float k_hat;
    float sigma_lat_m;
    float sigma_z_m;
    float thrust_n;
} AutopilotOutput;

typedef struct {
    AutopilotConfig cfg;
    AutopilotState state;
    const char *reason;
    uint64_t state_entered_ms;
    uint64_t last_step_ms;

    TargetEskf eskf;
    FlightSafety safety;

    /* Session & mission tracking */
    int session_active;
    int midflight_relaunch;
    unsigned wp_idx;
    float funnel_center_yaw_deg;
    float funnel_advance_m;
    float funnel_backoff_s;
    float takeoff_target_z_m;
    float d_standoff_m;
    float v_strike_eff_m_s;
    int speed_capped_by_tw;
    float last_impact_speed_m_s;

    /* Commit/Abort & ballistic strike state */
    float commit_ready_s;
    float abort_bad_s;
    float ballistic_fwd_speed_m_s;
    float ballistic_traveled_m;
    float ballistic_peak_vfwd_m_s;
    float ballistic_hold_yaw_deg;
    uint64_t last_impact_ms;

    /* Rotating Outpost phase-synchronized strike state */
    int outpost_atk_yaw_set;
    float outpost_atk_yaw_rad;
    int outpost_strike_plate;
    float outpost_strike_z_m;
    uint8_t outpost_plate_hits[3];

    /* Escape-vector arrest & two-phase retreat state */
    float arrest_peak_tilt_rad;
    float retreat_traveled_m;
    float retreat_target_m;
    int retreat_seen_fresh;
    int retreat_aborted_to_funnel;
    int retreat_braking_phase;
    int retreat_yaw_calm;

    /* Impact & counters */
    unsigned impact_count;
    unsigned miss_count;
    unsigned attack_attempts;
    unsigned session_strikes_completed;
    int last_impact_succeeded;

    /* Online free-flight vibration envelope (separates 2S/ICM42688P hover buzz from impacts) */
    float vib_fwd_floor_g;
    float vib_tot_floor_g;

    /* Additive vertical hover trim */
    float hover_az_trim;

    /* Outer-loop delay-lag oscillation detector (matches position_hold.c) */
    float rate_lpf_rad_s[2];
    int rate_lpf_init;
    float osc_lag_idx;

    /* Inverted / CrashFlip turtle state */
    uint64_t inverted_since_ms;
    unsigned turtle_substate; /* 0=disarm_dwell, 1=flip_pulse, 2=settle */
    uint64_t turtle_substate_ms;
    unsigned turtle_attempts;
    unsigned total_turtle_flips;
    int turtle_direction;

    /* Battery & landing */
    float battery_filtered_v;
    float battery_comp_v;
    float last_thrust_n;
    int battery_filter_init;
    uint64_t low_battery_since_ms;
    int low_battery_latched;
    uint64_t touchdown_since_ms;
    int landed;
} AutopilotCore;

void autopilot_config_default(AutopilotConfig *cfg);
void autopilot_apply_profile_defaults(AutopilotConfig *cfg, AutopilotMissionProfile profile);
void autopilot_core_reset(AutopilotCore *ap, const AutopilotConfig *cfg);
void autopilot_core_update_config(AutopilotCore *ap, const AutopilotConfig *cfg);
const char *autopilot_state_name(AutopilotState state);

/* Compute adaptive standoff distance & available T/W for a desired strike speed. */
float autopilot_compute_standoff(float strike_speed_m_s, float k_hat, float battery_v,
                                 float *v_strike_eff_out, int *capped_out, float *tw_avail_out);

/* Single shared 70 Hz step called identically by real drone (drone_shadow.c)
 * and 3D simulator (full_sim_bridge.c). Returns 0 on success. */
int autopilot_core_step(AutopilotCore *ap, uint64_t now_ms,
                        const AutopilotInput *in, AutopilotOutput *out);

#endif
