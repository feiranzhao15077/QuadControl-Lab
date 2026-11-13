"""Read-only B-to-C zero-tail embedding audit; no new flight or optimizer."""
import hashlib
from pathlib import Path
import numpy as np
from offline_pitch_model import ROOT, Case, read, write
from core.dynamics import inertia_tensor_body_kgm2


def main():
    out=ROOT/'runs/offline_pitch_embedding_v1';out.mkdir(exist_ok=False)
    b,c=Case('B'),Case('C')
    selected=read(ROOT/'runs/offline_pitch_selection_v1/selection.json')['chosen']
    folder=ROOT/selected['B']/'replay'
    x=np.load(folder/'control_states.npz')['states']
    u=np.load(folder/'commands.npz')['driver_radps']
    assert np.max(np.abs(x[:,17]))==0 and np.max(np.abs(u[:,4]))==0
    assert b.params.body.mass_kg==c.params.body.mass_kg
    assert b.params.environment.gravity_mps2==c.params.environment.gravity_mps2
    assert np.array_equal(inertia_tensor_body_kgm2(b.params),inertia_tensor_body_kgm2(c.params))
    for name in ['matrix','kt','kq','J','eta','taus','axes']:
        assert np.array_equal(getattr(b.aux,name),getattr(c.aux,name)),name
    assert np.array_equal(b.aux.wmax[:4],c.aux.wmax[:4])
    for name in ['CdA_m2','angular_damping_Nm_per_radps','torque_pulse_Nm','motion','acceptance']:
        assert b.cfg.get(name)==c.cfg.get(name),name
    yb,pb,hb,eb=b.f10.map(len(u),'serial')(x[:-1,:17].T,u[:,:4].T)
    yc,pc,hc,ec=c.f10.map(len(u),'serial')(x[:-1].T,u.T)
    state_diff=float(np.max(np.abs(np.asarray(yb)-np.asarray(yc)[:17])))
    power_diff=float(np.max(np.abs(np.asarray(pb)-np.asarray(pc))))
    tail=float(np.max(np.abs(np.asarray(yc)[17])))
    passed=state_diff<1e-12 and power_diff<1e-12 and tail==0
    write(out/'audit.json',dict(passed=passed,B_source=selected['B'],state_max_abs_difference=state_diff,
        model_power_max_abs_difference_W=power_diff,tail_state_max_radps=tail,
        interpretation='For this fixed geometry and zero tail, C reproduces B. C task-feasible set contains B; a worse optimized C candidate is not proof of a worse physical capability.',
        limits='Algebraic archived-trajectory audit, not a new C flight; does not repair the failed time-step refinement gates or certify NLP optimality.'))
    files=[Path(__file__),ROOT/'src/offline_pitch_model.py',folder/'control_states.npz',folder/'commands.npz',ROOT/selected['B']/'source_hashes.json']
    write(out/'provenance.json',{str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files})
    (out/'source.py').write_bytes(Path(__file__).read_bytes())
    print(read(out/'audit.json'))
    assert passed


if __name__=='__main__':main()
