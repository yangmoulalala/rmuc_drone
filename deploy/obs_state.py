"""Reference implementation of the 42-dim observation ASSEMBLY (the stateful part).

`sim/env.py:_obs()` builds the observation out of 8 instantaneous sensor values
plus a handful of history/state variables.  On the vehicle the policy itself is
trivial (two matrix multiplies); what actually breaks in deployment is this file:
forgetting `uv_prev`, appending the wrong action to `a_hist`, letting the
`o_dot` filter run only when a detection is valid, writing the *clipped*
derivative back into the filter state.  So it is isolated here and verified
against the simulator by deploy/test_obs.py.

Inputs per frame (what the front-end + IMU must deliver):
    g_b      (3,)  gravity direction in the BODY frame, unit vector
    w        (3,)  body angular rate [rad/s]
    uv       (2,)  gate centre in normalised image coords, right+/up+
    valid    bool  this frame had a detection (blob_ok)
    quad_ok  bool  a 4-edge fit succeeded -> normal available
    z_est    ()    range proxy from apparent area [m]
    aspect   ()    apparent width/height of the aperture (1.0 = frontal)
    n_b      (3,)  gate normal in the BODY frame (only used when quad_ok)
"""
from __future__ import annotations

import math

import numpy as np

OBS_DIM = 42

IDX = {
    "g_b": slice(0, 3), "w": slice(3, 6), "uv": slice(6, 8), "valid": 8,
    "log_r": 9, "aspect": 10, "n_b": slice(11, 14), "mode": 14,
    "uv_prev": slice(15, 17), "dlogr": 17, "age": 18,
    "a_hist": slice(19, 35), "o_b": slice(35, 38), "o_dot": slice(38, 41),
    "k_hat": 41,
}

LOG_R_MIN = math.log(0.2)
LOG_R_MAX = math.log(30.0)


class ObsAssembler:
    """Holds exactly the state the simulator keeps across frames.

    Parameters that MUST match the trained config (cfg/tuned.json).
    """

    def __init__(self, dt_ctrl=1.0 / 30.0, cam_width=2560, cam_height=1440,
                 f=1498.6873719203886, tilt_deg=12.0,
                 max_thrust=2.8, mass=0.060, dtype=np.float32):
        # float32 on purpose: the simulator runs in float32, and o_dot divides a
        # frame difference by dt = 1/30, which amplifies rounding by 30x.  A
        # float64 implementation differs from the simulator by 6e-5 on o_dot,
        # which is harmless physically but makes bit-comparison tests noisy.
        self.dtype = dtype
        self.dt = float(dt_ctrl)
        self.W = float(cam_width)
        self.H = float(cam_height)
        self.f = float(f)
        self.kx = self.W / (2.0 * self.f)      # normalised-u -> camera ray x
        self.ky = self.H / (2.0 * self.f)      # normalised-v -> camera ray y
        # R_bc: camera -> body.  Body FLU (x fwd, y left, z up), camera
        # (x right, y down, z optical), optical axis = body x tilted UP.
        a = math.radians(float(tilt_deg))
        c, s = math.cos(a), math.sin(a)
        self.R_bc = np.array([[0.0, s, c],
                              [-1.0, 0.0, 0.0],
                              [0.0, -c, s]], dtype=dtype)
        self.max_thrust = float(max_thrust)
        self.mass = float(mass)
        self.a_hover = (2.0 * self.mass * 9.81 / self.max_thrust) - 1.0
        self.reset()

    # ------------------------------------------------------------------
    def reset(self):
        """Call once at arming / episode start.  Mirrors env.reset():
        no uv history yet, and a_hist = [0,0,0,hover]."""
        self.prev_uv = None
        self.prev_logr = None
        self.o_prev = None
        self.o_dot_state = np.zeros(3, dtype=self.dtype)
        self.a_hist = np.zeros((4, 4), dtype=self.dtype)
        self.a_hist[3, 0] = self.a_hover
        self.age = 0.0
        self.k_hat = 1.0
        self._first = True
        self.last = np.zeros(OBS_DIM, dtype=self.dtype)

    # ------------------------------------------------------------------
    def frame(self, g_b, w, uv, valid, quad_ok, z_est, aspect, n_b,
              k_hat=1.0, sigma_v=0.0, rng=None):
        """Consume ONE camera frame and return obs(t).

        Ordering matches the simulator exactly:
          * `age` is updated with THIS frame's validity before being written
          * on an invalid frame uv / log_r are held (ZOH) and dlogr = 0
          * the o_dot filter advances every frame; its state stores the
            UNCLIPPED filtered value, while the observation is clipped
        """
        self.k_hat = float(k_hat)
        valid = 1.0 if valid else 0.0
        quad = 1.0 if (quad_ok and valid > 0.5) else 0.0
        uv = np.asarray(uv, dtype=self.dtype).reshape(2)

        # ---- the first frame seeds the history --------------------------
        # env.reset() sets prev_uv / prev_logr from the FIRST frame's raw
        # front-end output *regardless of whether that frame was valid*, and
        # _obs() then runs with valid as-is.  So on a lost first detection the
        # simulator keeps the current (bogus) uv and range rather than falling
        # back to "no idea".  Reproduced here exactly; getting this wrong sends
        # o_b to its 30 m clip and the policy sees a gate 30 m away.
        if self.prev_uv is None:
            self.prev_uv = uv.copy()
        if self.prev_logr is None:
            self.prev_logr = math.log(max(float(z_est), 0.2))

        # ---- hold-last-good behaviour -----------------------------------
        if valid > 0.5:
            logr_now = math.log(max(float(z_est), 0.2))
            uv_now = uv
        else:
            logr_now = self.prev_logr
            uv_now = self.prev_uv

        uv_prev = self.prev_uv
        dlogr = logr_now - self.prev_logr

        # ---- age: env.reset() leaves it at 0 for the very first frame,
        # every later frame is updated with ITS OWN validity before _obs() ---
        if self._first:
            age = 0.0
            self._first = False
        else:
            age = 0.0 if valid > 0.5 else min(self.age + 1.0, 5.0)
        self.age = age

        o = np.zeros(OBS_DIM, dtype=self.dtype)
        o[0:3] = np.asarray(g_b, dtype=self.dtype)
        o[3:6] = np.clip(np.asarray(w, dtype=self.dtype) / 10.0, -1.5, 1.5)
        o[6:8] = uv_now
        o[8] = valid
        o[9] = min(max(logr_now, LOG_R_MIN), LOG_R_MAX)
        o[10] = min(max(float(aspect) - 1.0, -1.5), 1.5)
        o[11:14] = np.asarray(n_b, dtype=self.dtype) * quad
        o[14] = quad
        o[15:17] = uv_prev
        o[17] = dlogr
        o[18] = age / 5.0
        o[19:35] = self.a_hist.reshape(-1)

        # ---- metric camera->gate vector + filtered derivative -----------
        z_h = math.exp(o[9])
        ray_c = np.array([uv_now[0] * self.kx, -uv_now[1] * self.ky, 1.0], dtype=self.dtype)
        ray_c /= max(np.linalg.norm(ray_c), 1e-6)
        o_b = z_h * (self.R_bc @ ray_c)

        if self.o_prev is None:
            o_dot = np.zeros(3, dtype=self.dtype)
        else:
            # one-frame difference divided by dt = 1/30 amplifying float32
            # rounding by 30x; this is the sim's own arithmetic, in the sim's
            # own order, so the residual is pure rounding (see test_obs.py)
            o_dot = (0.6 * self.o_dot_state
                     + 0.4 * ((o_b - self.o_prev) / self.dt))
            # state keeps the UNCLIPPED value (same as sim/env.py)
        self.o_dot_state = o_dot
        self.o_prev = o_b

        o[35:38] = np.clip(o_b, -30.0, 30.0)
        o[38:41] = np.clip(o_dot, -15.0, 15.0)
        o[41] = self.k_hat - 1.0

        # sigma_v models VIO velocity error.  On the vehicle that error is real
        # and comes from VIO, so it is NOT injected here: pass sigma_v=0 in
        # deployment.  (Bench-only, for studying sensitivity.)
        if sigma_v > 0.0:
            rng = rng or np.random.default_rng()
            o[38:41] += rng.normal(0.0, sigma_v, 3)

        # ---- advance history -------------------------------------------
        self.prev_uv = uv_now.copy()
        self.prev_logr = logr_now
        self.last = o
        return o

    # ------------------------------------------------------------------
    def push_action(self, a):
        """Record the action just SENT.  obs(t+1) carries it as the newest
        entry of a_hist -- that is how the policy sees the 55 ms command hold
        and the actuation lag."""
        self.a_hist = np.vstack([self.a_hist[1:], np.asarray(a, self.dtype)])


# ---------------------------------------------------------------------------
def action_to_command(a, max_thrust=2.8, max_rate=10.0):
    """Policy output -> [T (N), wx, wy, wz (rad/s)], identical to the first
    lines of sim/env.py:GapEnv.step()."""
    a = np.asarray(a, dtype=np.float64).reshape(4)
    T = (a[0] * 0.5 + 0.5) * max_thrust
    return float(T), a[1:] * max_rate
