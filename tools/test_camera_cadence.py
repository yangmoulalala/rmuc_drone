"""Physical latency and Python/C history parity at 70 FPS, plus legacy parity."""
import copy
import ctypes
from pathlib import Path
import subprocess
import tempfile

import numpy as np
import torch

from sim.env import GapEnv
from sim.params import load
from sim.quad import step
from train.temporal_policy import TemporalPolicy, HISTORY_INDICES, HISTORY_DELAYS


def main():
    torch.set_num_threads(2)
    p = load('cfg/hardware-current.json')
    assert (p.cam.width, p.cam.height, p.cam.proc_width) == (640, 480, 640)
    assert (p.cam.target_width,p.cam.target_height,p.cam.lamp_length)==(.135,.125,.056)
    assert abs(p.body.dt_ctrl*p.task.horizon-12) < 1e-10
    p.task.dr = False
    p.task.sigma_v = 0
    p.thrust.enabled = False
    env = GapEnv(p, 'cpu')
    env.reset(8)
    # Different episode delays select different historical commands. Compare
    # to an independent substep-by-substep timestamp lookup in a command tape.
    delays = torch.linspace(.047, .063, 8)
    env.delay_extra = delays-p.body.dt_ctrl
    tape = [env.u_prev.clone() for _ in range(env.command_queue.shape[1])]
    for k in range(12):
        a = torch.zeros(8, 4)
        a[:, 0] = -.4 + .03*k
        a[:, 1] = .01*k
        reference = env.s
        sub = copy.deepcopy(p)
        sub.body.n_sub = 1
        h = p.body.dt_ctrl/p.body.n_sub
        for j in range(p.body.n_sub):
            # tape[-1] was sent at t-dt. Each substep uses the newest command
            # whose send time plus the full latency is no later than now.
            age = torch.ceil((delays-j*h)/p.body.dt_ctrl-1e-6).long()
            commands = torch.stack(tape, 1)
            u = commands[torch.arange(8), commands.shape[1]-age]
            reference = step(reference, u, sub, h, dr=env.dr)
        env.step(a)
        for name in ('p', 'v', 'q', 'w', 'T'):
            torch.testing.assert_close(getattr(env.s, name), getattr(reference, name), atol=2e-6, rtol=1e-6)
        tape.append(env.u_prev.clone())
    before = env.command_queue.clone()
    mask = torch.arange(8) % 2 == 0
    env.reset_where(mask, env._obs())
    torch.testing.assert_close(env.command_queue[~mask], before[~mask], atol=0, rtol=0)
    assert (env.command_queue[mask, :, 1:] == 0).all()

    root = Path(__file__).resolve().parents[1]
    with tempfile.TemporaryDirectory() as tmp:
        lib = Path(tmp)/'obs.so'
        subprocess.run(['cc', '-shared', '-fPIC', '-O2', str(root/'onboard/obs.c'), '-lm', '-o', str(lib)], check=True)
        c = ctypes.CDLL(str(lib))
        class State(ctypes.Structure):
            _fields_ = [('initialized', ctypes.c_int), ('uv', ctypes.c_float*2),
                        ('logr', ctypes.c_float), ('have', ctypes.c_int),
                        ('o', ctypes.c_float*3), ('odot', ctypes.c_float*3),
                        ('actions', ctypes.c_float*16), ('age', ctypes.c_float)]
        class Timeline(ctypes.Structure):
            _fields_ = [('initial', State), ('states', State*64), ('times', ctypes.c_double*64),
                        ('last', ctypes.c_double), ('lost', ctypes.c_double),
                        ('actions', (ctypes.c_float*4)*64), ('start', ctypes.c_int), ('count', ctypes.c_int)]
        ptr = ctypes.c_void_p
        c.obs_timeline_reset.argtypes = [ptr, ctypes.c_float, ctypes.c_float]
        c.obs_frame_at.argtypes = [ptr, ctypes.c_double, ptr, ptr, ptr, ctypes.c_int,
                                  ctypes.c_int, ctypes.c_float, ctypes.c_float, ptr, ctypes.c_float, ptr]
        c.obs_action_at.argtypes = [ptr, ptr]
        timeline = Timeline()
        c.obs_timeline_reset(ctypes.byref(timeline), p.body.mass, p.body.max_thrust)
        env = GapEnv(p, 'cpu')
        original = env.perc.observe
        frame = [0]
        def observe(*args, **kwargs):
            result = original(*args, **kwargs)
            t = frame[0]*p.body.dt_ctrl
            result['uv'][:] = torch.tensor([.03*t, .05*np.sin(t)])
            result['z_est'][:] = 2+.1*t
            result['blob_ok'][:] = not (15 <= frame[0] < 23 or 31 <= frame[0] < 52)
            return result
        env.perc.observe = observe
        obs = env.reset(1)
        worst = 0.
        for k in range(180):
            raw = obs[0].numpy()
            gravity = np.ascontiguousarray(raw[:3])
            rates = np.ascontiguousarray(env.s.w[0].numpy())
            uv = np.ascontiguousarray(env.feat['uv'][0].numpy())
            normal = np.zeros(3, np.float32)
            actual = np.empty(42, np.float32)
            c.obs_frame_at(ctypes.byref(timeline), k*p.body.dt_ctrl, gravity.ctypes.data,
                           rates.ctypes.data, uv.ctypes.data, int(env.feat['blob_ok'][0]), 0,
                           float(env.feat['z_est'][0]), 1., normal.ctypes.data, 1., actual.ctypes.data)
            worst = max(worst, float(np.max(np.abs(raw-actual))))
            np.testing.assert_allclose(raw, actual, atol=3e-5, rtol=1e-5, err_msg=f'frame {k}')
            a = torch.tensor([[-.25, .01*np.sin(k), 0., 0.]], dtype=torch.float32)
            sent = a[0].numpy()
            c.obs_action_at(ctypes.byref(timeline), sent.ctypes.data)
            frame[0] += 1
            obs, _, _, _ = env.step(a)

        # C temporal history holds the latest causal sample (no interpolation).
        lib2 = Path(tmp)/'temporal.so'
        subprocess.run(['cc', '-shared', '-fPIC', '-O2', str(root/'onboard/temporal_obs.c'), '-o', str(lib2)], check=True)
        tc = ctypes.CDLL(str(lib2))
        class Temporal(ctypes.Structure):
            _fields_ = [('times', ctypes.c_double*256), ('values', (ctypes.c_float*20)*256),
                        ('start', ctypes.c_int), ('count', ctypes.c_int)]
        tc.temporal_obs_encode.argtypes = [ptr, ctypes.c_double, ptr, ptr]
        state = Temporal()
        pol = TemporalPolicy()
        pol.history_period_s = 1/70
        for k in range(160):
            raw = np.arange(42, dtype=np.float32)+np.float32(k/70)
            out = np.empty(142, np.float32)
            tc.temporal_obs_encode(ctypes.byref(state), k/70, raw.ctypes.data, out.ctypes.data)
            encoded = pol.encode(torch.from_numpy(raw)[None])[0].numpy()
            np.testing.assert_array_equal(encoded, out)
    print(f'PASS: full 47–63 ms latency, queued commands, partial reset, 70 Hz C observation parity (max {worst:g}), temporal C parity')


if __name__ == '__main__':
    main()
