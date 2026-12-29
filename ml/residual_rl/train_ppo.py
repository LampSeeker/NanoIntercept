"""Pure NumPy PPO trainer for 6-DoF Residual Guidance (18 -> 32 -> 32 -> 3, tanh).

- Separate Actor and Critic MLPs (last Actor layer zero-initialized so step 0 == pure OGL_SINGER_FOV).
- Learnable log_std initialized to -0.7, Adam optimizer, linear LR decay, global grad clip (max_norm=0.5).
- Domain Randomization (+/-20% tau_att, tau_thrust, maxRate, maxAccel, latency) + evasionG in [0.8, 2.5].
- Periodically evaluates deterministic policy on fixtures/eval_200_seeds.json and saves best_actor.npz.
"""

from __future__ import annotations

import argparse
import math
import time
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np

from env_6dof import Interceptor6DoFEnv, evaluate_policy, load_eval_fixtures


class TanhMLP:
    """Small 2-hidden-layer tanh MLP with analytical backprop and Adam state."""

    def __init__(self, in_dim: int, h1: int, h2: int, out_dim: int, seed: int = 0, zero_last: bool = False):
        rng = np.random.default_rng(seed)
        s1 = math.sqrt(2.0 / (in_dim + h1))
        s2 = math.sqrt(2.0 / (h1 + h2))
        s3 = math.sqrt(2.0 / (h2 + out_dim))
        self.params: List[np.ndarray] = [
            (rng.normal(0.0, s1, (in_dim, h1))).astype(np.float32),
            np.zeros(h1, dtype=np.float32),
            (rng.normal(0.0, s2, (h1, h2))).astype(np.float32),
            np.zeros(h2, dtype=np.float32),
            np.zeros((h2, out_dim), dtype=np.float32) if zero_last else (rng.normal(0.0, s3, (h2, out_dim))).astype(np.float32),
            np.zeros(out_dim, dtype=np.float32),
        ]
        self.m = [np.zeros_like(p) for p in self.params]
        self.v = [np.zeros_like(p) for p in self.params]
        self.step_count = 0

    def forward(self, x: np.ndarray) -> Tuple[np.ndarray, Tuple[np.ndarray, np.ndarray, np.ndarray]]:
        w1, b1, w2, b2, w3, b3 = self.params
        h1 = np.tanh(x @ w1 + b1)
        h2 = np.tanh(h1 @ w2 + b2)
        y = h2 @ w3 + b3
        return y, (x, h1, h2)

    def backward(self, grad_y: np.ndarray, cache: Tuple[np.ndarray, np.ndarray, np.ndarray]) -> List[np.ndarray]:
        x, h1, h2 = cache
        w1, _, w2, _, w3, _ = self.params
        dw3 = h2.T @ grad_y
        db3 = grad_y.sum(axis=0)
        dh2 = (grad_y @ w3.T) * (1.0 - h2 * h2)
        dw2 = h1.T @ dh2
        db2 = dh2.sum(axis=0)
        dh1 = (dh2 @ w2.T) * (1.0 - h1 * h1)
        dw1 = x.T @ dh1
        db1 = dh1.sum(axis=0)
        return [dw1, db1, dw2, db2, dw3, db3]

    def adam_step(self, grads: List[np.ndarray], lr: float, max_norm: float = 0.5) -> None:
        norm_sq = sum(float(np.sum(g * g)) for g in grads)
        norm = math.sqrt(norm_sq)
        scale = min(1.0, max_norm / max(norm, 1e-12))
        self.step_count += 1
        b1, b2, eps = 0.9, 0.999, 1e-8
        bc1 = 1.0 - b1 ** self.step_count
        bc2 = 1.0 - b2 ** self.step_count
        for i, (p, g) in enumerate(zip(self.params, grads)):
            gs = g * scale
            self.m[i] = b1 * self.m[i] + (1.0 - b1) * gs
            self.v[i] = b2 * self.v[i] + (1.0 - b2) * (gs * gs)
            m_hat = self.m[i] / bc1
            v_hat = self.v[i] / bc2
            p -= lr * (m_hat / (np.sqrt(v_hat) + eps))

    def copy_params(self) -> List[np.ndarray]:
        return [p.copy() for p in self.params]


def _gaussian_logprob(a: np.ndarray, mean: np.ndarray, log_std: np.ndarray) -> np.ndarray:
    std = np.exp(log_std)
    z = (a - mean) / std
    return -0.5 * np.sum(z * z + 2.0 * log_std + math.log(2.0 * math.pi), axis=-1)


def _compute_gae(
    rewards: List[float],
    values: List[float],
    dones: List[bool],
    last_value: float,
    gamma: float = 0.99,
    lam: float = 0.95,
) -> Tuple[np.ndarray, np.ndarray]:
    n = len(rewards)
    adv = np.zeros(n, dtype=np.float32)
    gae = 0.0
    for t in reversed(range(n)):
        next_val = last_value if t == n - 1 else values[t + 1]
        next_non_term = 0.0 if dones[t] else 1.0
        delta = rewards[t] + gamma * next_val * next_non_term - values[t]
        gae = delta + gamma * lam * next_non_term * gae
        adv[t] = gae
    ret = adv + np.asarray(values, dtype=np.float32)
    return adv, ret


def save_actor(path: Path, actor: TanhMLP, log_std: np.ndarray) -> None:
    w1, b1, w2, b2, w3, b3 = actor.params
    np.savez(path, w1=w1, b1=b1, w2=w2, b2=b2, w3=w3, b3=b3, log_std=log_std)


def make_deterministic_policy(actor: TanhMLP):
    w1, b1, w2, b2, w3, b3 = actor.params
    def _fn(obs: np.ndarray) -> np.ndarray:
        h1 = np.tanh(obs @ w1 + b1)
        h2 = np.tanh(h1 @ w2 + b2)
        return np.tanh(h2 @ w3 + b3)
    return _fn


def train(args: argparse.Namespace) -> None:
    out_dir = Path(__file__).resolve().parent
    fixtures = load_eval_fixtures(out_dir / "fixtures" / "eval_200_seeds.json")

    rng = np.random.default_rng(args.seed)
    envs = [Interceptor6DoFEnv(randomize=True, rng=np.random.default_rng(args.seed + i + 1)) for i in range(args.num_envs)]
    obs_list = [env.reset() for env in envs]

    actor = TanhMLP(18, 32, 32, 3, seed=args.seed, zero_last=True)
    critic = TanhMLP(18, 32, 32, 1, seed=args.seed + 100, zero_last=False)
    log_std = np.full(3, -0.7, dtype=np.float32)
    ls_m = np.zeros_like(log_std)
    ls_v = np.zeros_like(log_std)
    ls_step = 0

    # Establish step-0 baseline (matches pure OGL_SINGER_FOV because actor last layer is zero-initialized).
    base_res = evaluate_policy(make_deterministic_policy(actor), fixtures)
    best_hits = base_res["hits"]
    best_avg = base_res["avg_miss"]
    best_path = out_dir / "best_actor.npz"
    save_actor(best_path, actor, log_std)
    print(f"[iter 000] EVAL hits={best_hits}/200 ({100.0 * best_hits / 200:.1f}%) avg={best_avg:.3f}m max={base_res['max_miss']:.2f}m (saved best)", flush=True)

    # Track per-env active terminal-phase trajectories for clean credit assignment.
    ep_obs: List[List[np.ndarray]] = [[] for _ in envs]
    ep_act: List[List[np.ndarray]] = [[] for _ in envs]
    ep_logp: List[List[float]] = [[] for _ in envs]
    ep_rew: List[List[float]] = [[] for _ in envs]
    ep_val: List[List[float]] = [[] for _ in envs]

    t_start = time.time()
    for it in range(1, args.iterations + 1):
        lr_frac = max(0.08, 1.0 - (it - 1) / max(args.iterations, 1))
        actor_lr = args.actor_lr * lr_frac
        critic_lr = args.critic_lr * lr_frac

        buf_obs: List[np.ndarray] = []
        buf_act: List[np.ndarray] = []
        buf_logp: List[float] = []
        buf_adv: List[np.ndarray] = []
        buf_ret: List[np.ndarray] = []
        completed = 0

        # Collect completed episodes until we have enough active terminal transitions.
        while len(buf_obs) < args.batch_steps:
            obs_batch = np.stack(obs_list, axis=0)
            pre_mean, _ = actor.forward(obs_batch)
            vals, _ = critic.forward(obs_batch)
            std = np.exp(log_std)
            pre_act = pre_mean + rng.normal(0.0, 1.0, pre_mean.shape).astype(np.float32) * std
            logp = _gaussian_logprob(pre_act, pre_mean, log_std)
            u_act = np.tanh(pre_act)

            for i, env in enumerate(envs):
                active_before = env.lock_start_time is not None
                next_obs, rew, done, _ = env.step(u_act[i])
                if active_before:
                    ep_obs[i].append(obs_list[i])
                    ep_act[i].append(pre_act[i])
                    ep_logp[i].append(float(logp[i]))
                    ep_rew[i].append(rew)
                    ep_val[i].append(float(vals[i, 0]))
                obs_list[i] = next_obs

                if done:
                    if ep_rew[i]:
                        # Ensure terminal reward lands on the last active step even if miss triggered shortly after.
                        if not active_before:
                            ep_rew[i][-1] += rew
                        dones_arr = [False] * (len(ep_rew[i]) - 1) + [True]
                        adv, ret = _compute_gae(ep_rew[i], ep_val[i], dones_arr, 0.0)
                        buf_obs.extend(ep_obs[i])
                        buf_act.extend(ep_act[i])
                        buf_logp.extend(ep_logp[i])
                        buf_adv.append(adv)
                        buf_ret.append(ret)
                    ep_obs[i].clear()
                    ep_act[i].clear()
                    ep_logp[i].clear()
                    ep_rew[i].clear()
                    ep_val[i].clear()
                    completed += 1
                    obs_list[i] = env.reset()

        obs_arr = np.asarray(buf_obs, dtype=np.float32)
        act_arr = np.asarray(buf_act, dtype=np.float32)
        old_logp = np.asarray(buf_logp, dtype=np.float32)
        adv_arr = np.concatenate(buf_adv).astype(np.float32)
        ret_arr = np.concatenate(buf_ret).astype(np.float32)
        adv_arr = (adv_arr - adv_arr.mean()) / (adv_arr.std() + 1e-8)

        n_samples = len(obs_arr)
        mb = min(args.minibatch_size, n_samples)
        for _ in range(args.epochs):
            perm = rng.permutation(n_samples)
            for start in range(0, n_samples, mb):
                idx = perm[start:start + mb]
                if len(idx) < 8:
                    continue
                bx = obs_arr[idx]
                ba = act_arr[idx]
                bo = old_logp[idx]
                badv = adv_arr[idx]
                bret = ret_arr[idx:idx + 1] if False else ret_arr[idx]

                # Actor PPO clipped objective
                mean, a_cache = actor.forward(bx)
                new_logp = _gaussian_logprob(ba, mean, log_std)
                ratio = np.exp(np.clip(new_logp - bo, -10.0, 10.0))
                clipped = np.clip(ratio, 1.0 - args.clip_eps, 1.0 + args.clip_eps)
                use_unclipped = (badv * ratio) <= (badv * clipped)
                # d(-min(r*A, clip(r)*A)) / d(logp) = -r*A when unclipped else 0
                d_loss_d_logp = np.where(use_unclipped, -badv * ratio, 0.0) / float(len(idx))

                inv_var = np.exp(-2.0 * log_std)
                grad_mean = (d_loss_d_logp[:, None] * (ba - mean) * inv_var).astype(np.float32)
                a_grads = actor.backward(grad_mean, a_cache)
                actor.adam_step(a_grads, actor_lr, max_norm=0.5)

                # Update learnable log_std safely clamped to [-2.0, -0.2]
                z2 = ((ba - mean) ** 2) * inv_var
                grad_ls = (d_loss_d_logp[:, None] * (z2 - 1.0)).sum(axis=0).astype(np.float32)
                ls_step += 1
                ls_norm = float(np.linalg.norm(grad_ls))
                grad_ls *= min(1.0, 0.5 / max(ls_norm, 1e-12))
                ls_m = 0.9 * ls_m + 0.1 * grad_ls
                ls_v = 0.999 * ls_v + 0.001 * (grad_ls * grad_ls)
                log_std -= actor_lr * 0.25 * (ls_m / (1.0 - 0.9 ** ls_step)) / (np.sqrt(ls_v / (1.0 - 0.999 ** ls_step)) + 1e-8)
                log_std = np.clip(log_std, -2.0, -0.2)

                # Critic MSE loss
                v_pred, c_cache = critic.forward(bx)
                grad_v = ((v_pred[:, 0] - bret) * (2.0 / float(len(idx))))[:, None].astype(np.float32)
                c_grads = critic.backward(grad_v, c_cache)
                critic.adam_step(c_grads, critic_lr, max_norm=0.5)

        if it % args.eval_every == 0 or it == args.iterations:
            res = evaluate_policy(make_deterministic_policy(actor), fixtures)
            is_best = (res["hits"] > best_hits) or (res["hits"] == best_hits and res["avg_miss"] < best_avg)
            tag = ""
            if is_best:
                best_hits = res["hits"]
                best_avg = res["avg_miss"]
                save_actor(best_path, actor, log_std)
                tag = " *BEST*"
            print(
                f"[iter {it:03d}/{args.iterations}] ep={completed:02d} steps={n_samples:4d} "
                f"std={np.exp(log_std).mean():.3f} elapsed={time.time() - t_start:.1f}s | "
                f"EVAL hits={res['hits']}/200 ({100.0 * res['hits'] / 200:.1f}%) "
                f"avg={res['avg_miss']:.3f}m max={res['max_miss']:.2f}m{tag}",
                flush=True,
            )

    print(f"DONE best_hits={best_hits}/200 ({100.0 * best_hits / 200:.1f}%) avg={best_avg:.3f}m saved={best_path}")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--num-envs", type=int, default=16)
    p.add_argument("--iterations", type=int, default=120)
    p.add_argument("--batch-steps", type=int, default=1024)
    p.add_argument("--minibatch-size", type=int, default=256)
    p.add_argument("--epochs", type=int, default=6)
    p.add_argument("--actor-lr", type=float, default=3e-4)
    p.add_argument("--critic-lr", type=float, default=1e-3)
    p.add_argument("--clip-eps", type=float, default=0.2)
    p.add_argument("--eval-every", type=int, default=10)
    train(p.parse_args())
