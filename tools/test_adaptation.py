"""Causal sensor adaptation and legacy observation regression checks."""
import copy
import torch
from sim.adaptation import predict_force, update_gain
from sim.env import GapEnv
from sim.params import load


def main():
    p=load('cfg/hardware-current.json')
    p.task.thrust_feature=True
    p.task.thrust_estimator='imu'
    force=torch.tensor([1.]); gain=torch.ones(1)
    for _ in range(100):
        force=predict_force(force,torch.tensor([1.2]),torch.tensor([1.2]),p)
        gain=update_gain(gain,force/p.body.mass*1.13,force,p.body.mass)
    torch.testing.assert_close(gain,torch.tensor([1.13]),atol=4e-5,rtol=0)
    # The predictor cannot use unknown plant coefficients or DR parameters.
    other=copy.deepcopy(p); other.thrust.plant_c1*=1.5; other.thrust.plant_c2*=.7
    torch.testing.assert_close(predict_force(force,force,force,p),
                               predict_force(force,force,force,other),atol=0,rtol=0)
    frozen=update_gain(gain,torch.tensor([50.]),force,p.body.mass)
    torch.testing.assert_close(frozen,gain,atol=0,rtol=0)
    env=GapEnv(p,'cpu'); obs=env.reset(8)
    a=torch.zeros(8,4); a[:,0]=2*p.body.mass*9.81/p.body.max_thrust-1
    for _ in range(15): obs,_,_,_=env.step(a)
    torch.testing.assert_close(obs[:,41],env.sensor_gain-1)
    # Changing the legacy privileged estimate cannot alter the new feature.
    env.k_hat.fill_(1.4)
    torch.testing.assert_close(env._obs()[:,41],env.sensor_gain-1)
    before=env.sensor_gain.clone()
    obs=env.reset_where(torch.tensor([1,0,0,1,0,0,0,0],dtype=torch.bool),obs)
    torch.testing.assert_close(env.sensor_gain[[0,3]],torch.ones(2))
    torch.testing.assert_close(env.sensor_gain[[1,2,4,5,6,7]],before[[1,2,4,5,6,7]])
    # RAW sensitivity must not initialize invisible targets from truth or pass
    # simulated aspect to a frontend which reports aspect=1.
    raw=load('cfg/hardware-current.json')
    raw.cam.min_blob_px=1000.  # Explicitly force invisible targets for the cold-start regression.
    e=GapEnv(raw,'cpu'); x=e.reset(32,d_min=14.,d_max=15.)
    assert not x[:,8].any()
    assert not x[:,6:8].any() and not x[:,9].any() and not x[:,10].any()
    print('PASS: gain convergence, causal inputs, gating, partial resets, RAW cold-start/no-aspect leakage')

if __name__=='__main__':main()
