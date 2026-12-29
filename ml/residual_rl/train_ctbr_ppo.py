"""Pure NumPy PPO trainer for Residual CTBR (20 -> 32 -> 32 -> 4, tanh).

- Zero-initialized last Actor layer starts exactly at 55.0% (110/200) baseline.
- Proactive 75% FOV boundary penalty inside InterceptorCTBREnv.
- Saves best_ctbr_actor.npz whenever eval_200_seeds.json hits (or avg_miss tie-break) improves.
"""

from __future__ import annotations

import argparse
import time
from pathlib import Path
from typing import List

import numpy as np

from env_6dof import load_eval_fixtures
from env_ctbr import InterceptorCTBREnv, evaluate_ctbr_policy
from train_ppo import TanhMLP, _compute_gae, _gaussian_logprob, make_deterministic_policy


def save_ctbr_actor(path: Path, actor: TanhMLP, log_std: np.ndarray) -> None:
    w1, b1, w2, b2, w3, b3 = actor.params
    np.savez(path, w1=w1, b1=b1, w2=w2, b2=b2, w3=w3, b3=b3, log_std=log_std)


def train(args: argparse.Namespace) -> None:
    out_dir = Path(__file__).resolve().parent
    fixtures = load_eval_fixtures(out_dir / "fixtures" / "eval_200_seeds.json")

    rng = np.random.default_rng(args.seed)
    envs = [InterceptorCTBREnv(randomize=True, rng=np.random.default_rng(args.seed + i + 1)) for i in range(args.num_envs)]
    obs_list = [env.reset() for env in envs]

    actor = TanhMLP(20, 32, 32, 4, seed=args.seed, zero_last=True)
    critic = TanhMLP(20, 32, 32, 1, seed=args.seed + 100, zero_last=False)
    log_std = np.full(4, -0.6, dtype=np.float32)
    ls_m = np.zeros_like(log_std)
    ls_v = np.zeros_like(log_std)
    ls_step = 0

    base_res = evaluate_ctbr_policy(make_deterministic_policy(actor), fixtures)
    best_hits = base_res["hits"]
    best_avg = base_res["avg_miss"]
    best_path = out_dir / "best_ctbr_actor.npz"
    save_ctbr_actor(best_path, actor, log_std)
    print(f"[iter 000] EVAL hits={best_hits}/200 ({100.0 * best_hits / 200:.1f}%) avg={best_avg:.3f}m max={base_res['max_miss']:.2f}m (saved best)", flush=True)
    assert 109 <= best_hits <= 111, f"Expected ~110/200 zero-init baseline, got {best_hits}/200"

    ep_obs: List[List[np.ndarray]] = [[] for _ in envs]
    ep_act: List[List[np.ndarray]] = [[] for _ in envs]
    ep_logp: List[List[float]] = [[] for _ in envs]
    ep_rew: List[List[float]] = [[] for _ in envs]
    ep_val: List[List[float]] = [[] for _ in envs]

    t_start = time.time()
    total_sim_steps = 0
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
                total_sim_steps += 4
                if active_before:
                    ep_obs[i].append(obs_list[i])
                    ep_act[i].append(pre_act[i])
                    ep_logp[i].append(float(logp[i]))
                    ep_rew[i].append(rew)
                    ep_val[i].append(float(vals[i, 0]))
                obs_list[i] = next_obs

                if done:
                    if ep_rew[i]:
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
                bret = ret_arr[idx]

                mean, a_cache = actor.forward(bx)
                new_logp = _gaussian_logprob(ba, mean, log_std)
                ratio = np.exp(np.clip(new_logp - bo, -10.0, 10.0))
                clipped = np.clip(ratio, 1.0 - args.clip_eps, 1.0 + args.clip_eps)
                use_unclipped = (badv * ratio) <= (badv * clipped)
                d_loss_d_logp = np.where(use_unclipped, -badv * ratio, 0.0) / float(len(idx))

                inv_var = np.exp(-2.0 * log_std)
                grad_mean = (d_loss_d_logp[:, None] * (ba - mean) * inv_var).astype(np.float32)
                a_grads = actor.backward(grad_mean, a_cache)
                actor.adam_step(a_grads, actor_lr, max_norm=0.5)

                z2 = ((ba - mean) ** 2) * inv_var
                grad_ls = (d_loss_d_logp[:, None] * (z2 - 1.0)).sum(axis=0).astype(np.float32)
                ls_step += 1
                ls_norm = float(np.linalg.norm(grad_ls))
                grad_ls *= min(1.0, 0.5 / max(ls_norm, 1e-12))
                ls_m = 0.9 * ls_m + 0.1 * grad_ls
                ls_v = 0.999 * ls_v + 0.001 * (grad_ls * grad_ls)
                log_std -= actor_lr * 0.25 * (ls_m / (1.0 - 0.9 ** ls_step)) / (np.sqrt(ls_v / (1.0 - 0.999 ** ls_step)) + 1e-8)
                log_std = np.clip(log_std, -2.0, -0.2)

                v_pred, c_cache = critic.forward(bx)
                grad_v = ((v_pred[:, 0] - bret) * (2.0 / float(len(idx))))[:, None].astype(np.float32)
                c_grads = critic.backward(grad_v, c_cache)
                critic.adam_step(c_grads, critic_lr, max_norm=0.5)

        if it % args.eval_every == 0 or it == args.iterations:
            res = evaluate_ctbr_policy(make_deterministic_policy(actor), fixtures)
            is_best = (res["hits"] > best_hits) or (res["hits"] == best_hits and res["avg_miss"] < best_avg)
            tag = ""
            if is_best:
                best_hits = res["hits"]
                best_avg = res["avg_miss"]
                save_ctbr_actor(best_path, actor, log_std)
                tag = " *BEST*"
            print(
                f"[iter {it:03d}/{args.iterations}] sim_steps={total_sim_steps:,} ep={completed:03d} "
                f"std={np.exp(log_std).mean():.3f} elapsed={time.time() - t_start:.1f}s | "
                f"EVAL hits={res['hits']}/200 ({100.0 * res['hits'] / 200:.1f}%) "
                f"avg={res['avg_miss']:.3f}m max={res['max_miss']:.2f}m{tag}",
                flush=True,
            )

    print(f"DONE best_hits={best_hits}/200 ({100.0 * best_hits / 200:.1f}%) avg={best_avg:.3f}m total_sim_steps={total_sim_steps:,} saved={best_path}")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--num-envs", type=int, default=24)
    p.add_argument("--iterations", type=int, default=40)
    p.add_argument("--batch-steps", type=int, default=1024)
    p.add_argument("--minibatch-size", type=int, default=256)
    p.add_argument("--epochs", type=int, default=6)
    p.add_argument("--actor-lr", type=float, default=5e-4)
    p.add_argument("--critic-lr", type=float, default=1.2e-3)
    p.add_argument("--clip-eps", type=float, default=0.2)
    p.add_argument("--eval-every", type=int, default=5)
    train(p.parse_args())
