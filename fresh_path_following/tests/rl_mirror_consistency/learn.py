"""Train the same closed-loop M-s04 PPO actor with a soft action-mirror penalty.

On measured training inputs x we penalize ((mu(x) + mu(Mx)) / sigma)**2.
The reflected input enters the actor only, with no synthetic reward or transition.
"""
import math
import runpy
from pathlib import Path

import numpy as np


# Keep the original policy map, measured rewards, value baseline and PPO constants.
_base = runpy.run_path(str(Path(__file__).resolve().parents[1] / "rl_hidden_closed_loop" / "learn.py"))
initial_weights = _base["initial_weights"]
_episode = _base["_episode"]
_layers = _base["_layers"]
_json_layers = _base["_json_layers"]
_forward = _base["_forward"]
_backward = _base["_backward"]
_advantages = _base["_advantages"]
_censored = _base["_censored"]
CLIP_RATIO = _base["CLIP_RATIO"]
STRAIGHT_COST = _base["STRAIGHT_COST"]
LEARNING_RATE = _base["LEARNING_RATE"]
MAX_KL = _base["MAX_KL"]

MIRROR_WEIGHT = .03
MIRROR_SIGNS = np.array([-1., -1., 1., -1., -1., -1., -1., -1., -1., -1., -1., -1.])


def update(network, weights, episodes, seed, sigma, mirror_weight=MIRROR_WEIGHT):
    """Take one on-policy PPO update; return JSON-ready weights and diagnostics."""
    if len(episodes) < 3 or not (.03 <= sigma <= .4):
        raise ValueError("Need independent training episodes and valid exploration sigma")
    if not math.isfinite(mirror_weight) or mirror_weight < 0:
        raise ValueError("Mirror weight must be finite and nonnegative")
    traces = [_episode(ep) for ep in episodes]
    obs = np.concatenate([t[0] for t in traces])
    action = np.concatenate([t[1] for t in traces])
    wt = np.concatenate([np.full(len(x), factor/len(x)) for x, _, _, factor in traces])
    wt /= wt.sum()
    w1, b1 = np.asarray(network["w1"],dtype=float), np.asarray(network["b1"],dtype=float)
    h1 = np.maximum(obs @ w1.T + b1, 0.)
    mirror_h1 = np.maximum((obs * MIRROR_SIGNS) @ w1.T + b1, 0.)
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
        if mirror_weight:
            _, mirrored = _forward(mirror_h1, pars)
            value -= mirror_weight * (wt @ ((mean + mirrored) / sigma)**2)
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
            if mirror_weight:
                mirror_h2, mirrored = _forward(mirror_h1[ix], pars)
                # Both responses enter the same penalty and have the same upstream derivative.
                mirror_dy = -2*mirror_weight*(len(obs)/len(ix))*wt[ix]*(mu + mirrored)/sigma**2
                grads = _backward(h1[ix], h2, mu, pars[2], dy + mirror_dy)
                symmetric_grads = _backward(mirror_h1[ix], mirror_h2, mirrored, pars[2], mirror_dy)
                grads = [g + symmetric_g for g, symmetric_g in zip(grads, symmetric_grads)]
            else:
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
    _, mirror_initial = _forward(mirror_h1, old)
    _, mirror_final = _forward(mirror_h1, best)
    differences = [a-b for a,b in zip(best,old)]
    return _json_layers(best), {
        "ticks": len(obs), "training_episodes": len(traces), "complete": sum(bool(ep["complete"]) for ep in episodes),
        "mirror_weight": float(mirror_weight),
        "mirror_error_before_deg": float(3.2 * (wt @ abs(initial + mirror_initial))),
        "mirror_error_after_deg": float(3.2 * (wt @ abs(final_mean + mirror_final))),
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
