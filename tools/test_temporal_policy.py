"""History causality/reset, exact warm start and Python/C timestamp parity."""
import ctypes
from pathlib import Path
import subprocess
import tempfile
import numpy as np
import torch
from train.policy import Policy
from train.temporal_policy import TemporalPolicy, HISTORY_INDICES, HISTORY_DELAYS, TEMPORAL_DIM


def main():
    torch.manual_seed(55)
    base = Policy(hidden=192)
    pol = TemporalPolicy(); pol.initialize(base.state_dict())
    for k in range(40):
        raw = torch.randn(4, 42)
        torch.testing.assert_close(pol(raw), base(raw), atol=1e-7, rtol=1e-6)
    pol.reset_history()
    stream = torch.randn(90, 4, 42)
    encoded = []
    for k, raw in enumerate(stream):
        x = pol.encode(raw); encoded.append(x)
        for j, delay in enumerate(HISTORY_DELAYS):
            torch.testing.assert_close(x[:,42+20*j:42+20*(j+1)],
                stream[max(0,k-delay),:,HISTORY_INDICES], atol=0, rtol=0)
    pol.reset_history()
    torch.testing.assert_close(pol.encode(stream[0]), encoded[0], atol=0, rtol=0)
    root = Path(__file__).resolve().parents[1]
    with tempfile.TemporaryDirectory() as tmp:
        lib = Path(tmp)/'temporal.so'
        subprocess.run(['cc','-shared','-fPIC','-O2','-Wall','-Wextra','-Werror',
                        str(root/'onboard/temporal_obs.c'),'-o',str(lib)],check=True)
        c = ctypes.CDLL(str(lib))
        class State(ctypes.Structure):
            _fields_=[('times',ctypes.c_double*256),('values',(ctypes.c_float*20)*256),
                      ('start',ctypes.c_int),('count',ctypes.c_int)]
        c.temporal_obs_encode.argtypes=[ctypes.POINTER(State),ctypes.c_double,
                                      ctypes.c_void_p,ctypes.c_void_p]
        for rate in (30,120):
            state = State(); c.temporal_obs_reset(ctypes.byref(state))
            for k in range(rate*4):
                t = k/rate
                raw = (np.arange(42,dtype=np.float32)+np.float32(t))
                out = np.empty(TEMPORAL_DIM,dtype=np.float32)
                assert c.temporal_obs_encode(ctypes.byref(state),t,raw.ctypes.data,out.ctypes.data)==0
                for j,delay in enumerate(HISTORY_DELAYS):
                    wanted = max(0,t-delay/30.)
                    expected = np.array(HISTORY_INDICES,dtype=np.float32)+np.float32(wanted)
                    np.testing.assert_allclose(out[42+20*j:42+20*(j+1)],expected,atol=2e-6,rtol=0)
            assert c.temporal_obs_encode(ctypes.byref(state),t,raw.ctypes.data,out.ctypes.data)==-1
    print('PASS: exact warm start, causal multiscale history, reset and 30/120 Hz C parity')

if __name__ == '__main__': main()
