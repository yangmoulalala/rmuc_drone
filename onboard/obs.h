#ifndef DRONE_OBS_H
#define DRONE_OBS_H

#define OBS_DIM 42

typedef struct {
    int initialized;
    float prev_uv[2];
    float prev_logr;
    int have_o_prev;
    float o_prev[3];
    float o_dot_state[3];
    float action_history[16];
    float age;
} ObsState;

void obs_reset(ObsState *state, float mass, float max_thrust);
void obs_frame(ObsState *state, const float g_b[3], const float rates[3],
               const float uv[2], int valid, int quad_ok, float z_est,
               float aspect, const float n_b[3], float k_hat,
               float dt, float obs[OBS_DIM]);
void obs_push_action(ObsState *state, const float action[4]);

/* Sample the trained 30 Hz history while evaluating fresh camera frames. */
#define OBS_TIMELINE_CAPACITY 64
#define OBS_TRAIN_PERIOD (1.0 / 30.0)
typedef struct {
    ObsState initial, states[OBS_TIMELINE_CAPACITY];
    double times[OBS_TIMELINE_CAPACITY], last_time, lost_time;
    float actions[OBS_TIMELINE_CAPACITY][4];
    int start, count;
} ObsTimeline;
void obs_timeline_reset(ObsTimeline *timeline, float mass, float max_thrust);
void obs_frame_at(ObsTimeline *timeline, double time_s,
                  const float g_b[3], const float rates[3], const float uv[2],
                  int valid, int quad_ok, float z_est, float aspect,
                  const float n_b[3], float k_hat, float obs[OBS_DIM]);
void obs_action_at(ObsTimeline *timeline, const float applied[4]);

#endif
