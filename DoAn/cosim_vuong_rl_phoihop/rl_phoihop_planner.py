"""RL phoi hop hai tay chinh sua ke hoach cua bo lap ke hoach theo luat.

Luong: plan_fold (luat) -> duong tham chieu TCP -> chinh sach PPO (rl_phoihop/models/ppo_s0.npz) quyet dinh toc do tien,
do lech ngang dy va do nang dz cua moi tay -> ke hoach moi (cung dinh dang). Neu RL that bai hoac ke hoach moi khong
qua kiem tra an toan thi TRA VE KE HOACH LUAT (khong bao gio te hon luat ve an toan).

Dung trong camera_server:  UR5E_PLANNER=rl_phoihop  (mac dinh 'luat' = khong dung RL).
"""
import os, sys, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..'))
RL_DIR = os.environ.get('UR5E_RL_DIR', os.path.join(ROOT, 'rl_phoihop'))
if RL_DIR not in sys.path: sys.path.insert(0, RL_DIR)
import ppo_phoihop as P
import env_phoihop as E

SIDES = ('l', 'r')
DT = 0.02
_CACHE = {}


def _load(model=None):
    model = model or os.environ.get('UR5E_RL_MODEL') or os.path.join(RL_DIR, 'models', 'ppo_s0.npz')
    if model not in _CACHE:
        env = E.DualEnv([], seed=0, unit_cwd=os.path.join(ROOT, 'dean_yumi'))
        agent = P.Agent(E.OBS_DIM, E.ACT_DIM); agent.load(model)
        _CACHE[model] = (env, agent)
    return _CACHE[model]


def make_ref(task, plan):
    """Duong tham chieu (Q, p, R, gi, ri) lay tu chinh ke hoach luat."""
    ref = dict(Q={}, p={}, R={})
    for s in SIDES:
        Q = np.asarray(plan['Q'][s]); ref['Q'][s] = Q
        fk = [task.K.fk(s, q) for q in Q]
        ref['p'][s] = np.array([a for a, b in fk]); ref['R'][s] = np.array([b for a, b in fk])
    ev = plan['events']
    ref['gi'] = [i for i, e in ev.items() if e[0][0] == 'grasp'][0]
    ref['ri'] = [i for i, e in ev.items() if e[0][0] == 'release'][0]
    return ref


def refine(task, plan, model=None, log=print):
    """Tra ve (ke_hoach, thong_tin). thong_tin['planner'] = 'rl_phoihop' hoac 'luat' (du phong), kem ly do."""
    t0 = time.time()
    out = dict(planner='luat', reason='', rl_s=0.0)
    try:
        env, agent = _load(model)
        ref = make_ref(task, plan)
        o = env.reset(ref=ref, scenario='fwd'); d = False
        while not d:
            o, r, d, info = env.step(agent.act(o, deterministic=True)[0])
        out.update(complete=bool(info.get('complete')), crash=bool(info.get('crash')), timeout=bool(info.get('timeout')),
                   rl_min_clear_mm=1000 * float(info['min_clear']), rl_T=float(info['T']))
        if not info.get('complete'):
            out['reason'] = 'RL khong hoan thanh (%s)' % ('va cham' if info.get('crash') else 'het thoi gian')
            return plan, _fin(out, t0)
        n = min(len(env.hist['l']), len(env.hist['r']))
        new = dict(plan); new['Q'] = {s: np.array(env.hist[s][:n]) for s in SIDES}
        N0 = len(plan['Q']['l']); Gn = {}
        for s in SIDES:
            f = np.clip(np.array(env.phih[s][:n]), 0, 1) * (N0 - 1)
            Gn[s] = np.interp(f, np.arange(N0), plan['G'][s])
        f = np.clip(np.array(env.phih['l'][:n]), 0, 1) * (N0 - 1)
        new['G'] = Gn; new['phases'] = [plan['phases'][int(round(x))] for x in f]
        evs = {}
        for (k, s), i in env.ev.items(): evs.setdefault(int(min(i, n - 2)), []).append(('grasp' if k == 'g' else 'release', s))
        if sum(len(v) for v in evs.values()) != 4:
            out['reason'] = 'RL thieu su kien kep/tha'; return plan, _fin(out, t0)
        new['events'] = evs
        chk = task.safe.check_plan(new['Q'], DT)
        if not (chk['limit_ok'] and chk['vel_ok'] and chk['collision_free']):
            out['reason'] = 'ke hoach RL khong qua kiem tra an toan (gioi han=%s van toc=%s va cham=%s)' % (chk['limit_ok'], chk['vel_ok'], chk['collision_free'])
            return plan, _fin(out, t0)
        new['check'] = dict(plan.get('check', {}), max_qd=float(chk['max_qd']))
        out['planner'] = 'rl_phoihop'; out['T_plan'] = n * DT; out['T_rule'] = N0 * DT
        return new, _fin(out, t0)
    except Exception as exc:                                    # moi loi cua RL -> quay ve luat
        out['reason'] = '%s: %s' % (type(exc).__name__, str(exc)[:160])
        return plan, _fin(out, t0)


def _fin(out, t0):
    out['rl_s'] = time.time() - t0
    return out
