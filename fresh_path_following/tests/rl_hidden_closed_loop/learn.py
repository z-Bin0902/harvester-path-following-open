"""Measured, on-policy updates to M-s04's second hidden layer and output.

MATLAB samples clip(normal(actor(x), sigma), -1, 1) before integrating the
command. Its logged normalized request has a density inside the interval and
a probability mass at each endpoint. Both participate in the policy gradient.
"""
import math
from pathlib import Path

import numpy as np


GAMMA = .985
LAMBDA = .96
CLIP_RATIO = .20
MAX_KL = .08
STRAIGHT_COST = .03
LEARNING_RATE = .00075
KEYS = ("w2", "b2", "w3", "b3")
SHAPES = ((64, 64), (64,), (64,), ())
EY_SCALE_CM = 200.0  # rl_td3_config: observation(1) = measured e_y / 2 m.


def _layers(weights):
    mats = [np.array(weights[k], dtype=float, copy=True) for k in KEYS]
    if any(a.shape != shape or not np.all(np.isfinite(a)) for a, shape in zip(mats, SHAPES)):
        raise ValueError("Invalid second hidden layer or output head")
    return mats


def _json_layers(mats):
    # The policy is published and executed in single precision by MATLAB.
    return {k: p.astype(np.float32).tolist() for k, p in zip(KEYS, mats)}


def initial_weights(network):
    return _json_layers(_layers(network))


def _forward(h1, layers):
    w2, b2, w3, b3 = layers
    h2 = np.maximum(h1 @ w2.T + b2, 0.)
    mu = np.tanh(h2 @ w3 + b3)
    return h2, mu


def _backward(h1, h2, mean, w3, dout):
    dz = dout * (1. - mean**2)
    dh = (dz[:, None] * w3) * (h2 > 0.)
    return [dh.T @ h1, dh.sum(axis=0), h2.T @ dz, dz.sum()]


def _censored(action, mean, sigma):
    """Joint per-sample log likelihood and its derivative w.r.t. mean."""
    z = (action - mean) / sigma
    logp = -.5*z*z - math.log(sigma * math.sqrt(2*math.pi))
    dlog = z / sigma
    for sign in (-1, 1):
        choose = action == sign
        if not np.any(choose):
            continue
        # mass = P(sign * raw >= 1), where sign * raw is Gaussian.
        arg = (1. - sign * mean[choose]) / sigma
        mass = np.fromiter((.5*math.erfc(t/math.sqrt(2)) for t in arg), float)
        mass = np.maximum(mass, np.finfo(float).tiny)
        logp[choose] = np.log(mass)
        dlog[choose] = sign*np.exp(-.5*arg*arg) / (sigma*math.sqrt(2*math.pi)*mass)
    return logp, dlog


def _backsum(x, decay):
    v = np.empty(len(x))
    acc = 0.
    for i in range(len(x)-1, -1, -1):
        acc = x[i] + decay*acc
        v[i] = acc
    return v


def _episode(ep):
    if ep.get("phase", "train") != "train":
        raise ValueError("Learning accepts training trajectories only")
    material = ep["features"]
    data = (np.loadtxt(material, delimiter=",", ndmin=2)
            if isinstance(material, (str, Path)) else np.asarray(material))
    if (data.ndim != 2 or data.shape[1] != 15 or len(data) < 1 or
            not np.all(np.isfinite(data)) or not np.all(np.diff(data[:, 0]) > 0)):
        raise ValueError("Invalid valid-tick features table")
    obs = data[:, 1:13]
    action = data[:, 13]
    if np.any(np.abs(action) > 1.):
        raise ValueError("Logged normalized request out of range")
    segment = np.flatnonzero(abs(obs[:, 6]) > 1.e-7)  # public piecewise constant reference
    scale = float(ep["reference_full_cm"])
    bend_scale = float(ep["reference_segment_cm"])
    if not (math.isfinite(scale) and scale > 0 and math.isfinite(bend_scale) and bend_scale > 0):
        raise ValueError("Missing frozen training FG normalization")
    low_speed = ep["speed_mps"] <= 1.25
    share = .80 if low_speed else .50
    ey = EY_SCALE_CM * obs[:, 0]
    # Normalize by the separate full/segment sample counts so a long straight
    # cannot erase the bend contribution. The per-step normalized squared
    # error is capped; failed rollouts additionally receive a terminal cost.
    cost = np.minimum((ey / scale)**2, 25.)
    if len(segment):
        inside = slice(segment[0], segment[-1]+1)
        cost *= 1.-share
        cost[inside] += share * len(obs)/len(ey[inside]) * np.minimum((ey[inside]/bend_scale)**2, 25.)
    # A sample's action affects following measurements, not its own error.
    reward = -np.r_[cost[1:], 0.]
    if not ep["complete"]:
        reward[-1] -= 60.
    return obs, action, reward, (1. if low_speed else .4)


def _advantages(obs, first, traces, weights):
    # State-only baseline, with independent coefficients for predicting each
    # held-out training episode. No full trajectory truth or FG action enters.
    raw = np.column_stack((first, obs, obs[:, 0]**2, obs[:, 1]**2,
                           abs(obs[:, [0, 1, 6, 9, 10, 11]])))
    center = weights @ raw
    spread = np.sqrt(weights @ ((raw-center)**2))
    design = np.column_stack((np.ones(len(obs)), (raw-center)/np.maximum(.05, spread)))
    matrices, vectors, indices = [], [], []
    pos = 0
    for x, _, reward, _ in traces:
        ix = slice(pos, pos+len(x))
        indices.append(ix)
        d = design[ix]
        dw = weights[ix, None] * d
        matrices.append(dw.T @ d)
        vectors.append(dw.T @ _backsum(reward, GAMMA))
        pos += len(x)
    gram = sum(matrices)
    cross = sum(vectors)
    ridge = np.eye(len(gram)) * .04
    ridge[0, 0] = .0001
    adv = np.empty(len(obs))
    for i, (_, _, reward, _) in enumerate(traces):
        ix = indices[i]
        # Clip value extrapolation at the finite reward scale of this batch.
        coef = np.linalg.solve(gram-matrices[i]+ridge, cross-vectors[i])
        value = np.clip(design[ix] @ coef, -2500., 0.)
        td = reward + GAMMA*np.r_[value[1:], 0.] - value
        adv[ix] = _backsum(td, GAMMA*LAMBDA)
    centered = adv - weights @ adv
    return np.clip(centered / max(np.sqrt(weights @ (centered**2)), 1.e-7), -6., 6.)


def update(network, weights, episodes, seed, sigma):
    """Take one on-policy PPO update; return JSON-ready weights and diagnostics."""
    if len(episodes) < 3 or not (.03 <= sigma <= .4):
        raise ValueError("Need independent training episodes and valid exploration sigma")
    traces = [_episode(ep) for ep in episodes]
    obs = np.concatenate([t[0] for t in traces])
    action = np.concatenate([t[1] for t in traces])
    wt = np.concatenate([np.full(len(x), factor/len(x)) for x, _, _, factor in traces])
    wt /= wt.sum()
    w1, b1 = np.asarray(network["w1"],dtype=float), np.asarray(network["b1"],dtype=float)
    h1 = np.maximum(obs @ w1.T + b1, 0.)
    old = _layers(weights)
    _, initial = _forward(h1, old)
    log_old, _ = _censored(action, initial, sigma)
    center_ticks = abs(initial)<.45
    exploration_rms = float(np.sqrt(np.mean((action[center_ticks]-initial[center_ticks])**2))) if np.any(center_ticks) else None
    if center_ticks.sum() >= 100 and not (.55*sigma < exploration_rms < 1.55*sigma):
        raise ValueError(f"Measured exploration RMS {exploration_rms} inconsistent with sigma {sigma}")
    advantage = _advantages(obs, h1, traces, wt)
    neutral = np.zeros((4, 12))
    neutral[:, 2] = [.4, .5, .625, 1.]
    straight_h1 = np.maximum(neutral@w1.T + b1, 0.)
    _, straight_old = _forward(straight_h1, old)

    def objective(pars):
        _, mean = _forward(h1, pars)
        new_log, _ = _censored(action, mean, sigma)
        ratio = np.exp(np.clip(new_log-log_old,-25,25))
        gain = wt @ np.minimum(ratio*advantage,
                               np.clip(ratio, 1.-CLIP_RATIO, 1.+CLIP_RATIO)*advantage)
        _, sm = _forward(straight_h1, pars)
        value = gain - STRAIGHT_COST*np.mean(((sm-straight_old)/sigma)**2)
        # Data processing bounds KL of the clipped requests by the pre-clip KL.
        kl = .5*(wt @ ((mean-initial)/sigma)**2)
        return float(value), float(kl)

    pars = [a.copy() for a in old]
    best = [a.copy() for a in old]
    start_score, _ = objective(old)
    best_score, best_kl = start_score, 0.
    m1 = [np.zeros_like(a) for a in old]
    m2 = [np.zeros_like(a) for a in old]
    rng = np.random.default_rng(seed)
    iteration = 0
    for _ in range(5):
        # All samples occur once per epoch; wt preserves the per-scene weights.
        for ix in np.array_split(rng.permutation(len(obs)), 4):
            if not len(ix):
                continue
            iteration += 1
            h2, mu = _forward(h1[ix], pars)
            logp, dlog = _censored(action[ix], mu, sigma)
            ratio = np.exp(np.clip(logp-log_old[ix],-25,25))
            adv = advantage[ix]
            active = ((adv>=0)&(ratio<1+CLIP_RATIO)) | ((adv<0)&(ratio>1-CLIP_RATIO))
            dy = len(obs)/len(ix) * wt[ix] * adv * ratio * dlog * active
            grads = _backward(h1[ix], h2, mu, pars[2], dy)
            nh2, nmu = _forward(straight_h1, pars)
            penalty = -2*STRAIGHT_COST*(nmu-straight_old)/(len(nmu)*sigma*sigma)
            aux = _backward(straight_h1, nh2, nmu, pars[2], penalty)
            for j,(g,a) in enumerate(zip(grads,aux)):
                g = g + a
                m1[j] = .9*m1[j]+.1*g
                m2[j] = .999*m2[j]+.001*g*g
                step = m1[j]/(1-.9**iteration)/(np.sqrt(m2[j]/(1-.999**iteration))+1.e-8)
                pars[j] = pars[j]+LEARNING_RATE*step
            trial = _layers(_json_layers(pars))
            obj,kl = objective(trial)
            if kl <= MAX_KL and obj > best_score:
                best, best_score, best_kl = trial, obj, kl
            if kl > MAX_KL:
                # A large Adam step can overshoot even on the first minibatch.
                # Retain the last improving point on its segment from behavior.
                fraction = min(.85, math.sqrt(MAX_KL/kl)*.95)
                for _shrink in range(8):
                    limited = _layers(_json_layers([o+fraction*(u-o) for o,u in zip(old, trial)]))
                    limited_score, limited_kl = objective(limited)
                    if limited_kl <= MAX_KL and limited_score > best_score:
                        best, best_score, best_kl = limited, limited_score, limited_kl
                        break
                    fraction *= .5
                break
        else:
            continue
        break
    _, final_mean = _forward(h1,best)
    differences = [a-b for a,b in zip(best,old)]
    return _json_layers(best), {
        "ticks": len(obs), "training_episodes": len(traces), "complete": sum(bool(ep["complete"]) for ep in episodes),
        "sigma": float(sigma), "exploration_interior_rms": exploration_rms,
        "request_clipped_fraction": float(np.mean(np.abs(action)==1.)),
        "ppo_objective_gain": best_score-start_score, "kl_upper_bound": best_kl,
        "optimizer_steps_attempted": iteration,
        "weighted_mean_action_shift_deg": float(3.2 * (wt @ abs(final_mean-initial))),
        "max_action_shift_deg": float(3.2 * np.max(abs(final_mean-initial))),
        "changed_hidden2": int(sum(np.count_nonzero(a) for a in differences[:2])),
        "changed_output": int(sum(np.count_nonzero(a) for a in differences[2:])),
        "hidden2_delta_l2": float(np.sqrt(sum(np.sum(a*a) for a in differences[:2]))),
        "output_delta_l2": float(np.sqrt(sum(np.sum(a*a) for a in differences[2:]))),
    }
