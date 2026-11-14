#ifndef DRONE_POLICY_RUNTIME_H
#define DRONE_POLICY_RUNTIME_H

void policy_forward(const float *obs, float *action);
int policy_observation_dim(void);
const char *policy_identity(void);
int policy_hardware_matches(float mass_kg, float tilt_deg);
void policy_to_command(const float *action, float max_thrust, float max_rate,
                       float command[4]);

#endif
