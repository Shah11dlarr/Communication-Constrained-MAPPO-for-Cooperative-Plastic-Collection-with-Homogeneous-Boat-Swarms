#!/usr/bin/env python3
"""
Phase 2 (v2): Communication-Constrained MAPPO (CTDE) Trainer & Benchmark Suite
- Decentralized Shared Actor with Agent-ID + Delayed/Lossy Peer Belief + Claim Features (36-D)
- Centralized Critic with Global State (111-D)
- Dense potential-based shaping + strong anti-overlap cooperative reward
- Benchmarks: Random vs Greedy_NoClaim vs MAPPO (CTDE) at 0%, 15%, 30% packet loss
"""
import os
os.environ["CUDA_VISIBLE_DEVICES"] = ""

import json
import math
import random
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
import torch.optim as optim
from torch.distributions import Categorical

torch.set_num_threads(4)

SEED = 42
random.seed(SEED)
np.random.seed(SEED)
torch.manual_seed(SEED)

NUM_AGENTS = 3
NUM_CLUSTERS = 6
MAX_CAP = 4
# Own(5) + AgentID(3) + 2 Peers rel xy(4) + 6 clusters * (dist, rem, peer_claim, my_claim)(24) = 36
OBS_DIM = 5 + NUM_AGENTS + (NUM_AGENTS - 1) * 2 + NUM_CLUSTERS * 4
GLOBAL_STATE_DIM = OBS_DIM * NUM_AGENTS + NUM_AGENTS  # 111
ACT_DIM = NUM_CLUSTERS + 1  # 0..5 clusters C1..C6, 6 = Return to Dock


class MarineDebrisSwarmEnv:
    def __init__(self, packet_loss: float = 0.15, delay_steps: int = 1, max_steps: int = 100):
        self.packet_loss = packet_loss
        self.delay_steps = delay_steps
        self.max_steps = max_steps
        self.speed = 4.5
        self.pickup_r = 3.5
        self.dock_r = 4.5
        self.reset()

    def reset(self, rng: random.Random = None):
        r = rng or random
        self.step_count = 0
        self.docks = [(-10.0, 0.0), (0.0, 0.0), (10.0, 0.0)]
        self.pos = [list(d) for d in self.docks]
        self.vel = [[0.0, 0.0] for _ in range(NUM_AGENTS)]
        self.load = [0, 0, 0]
        self.battery = [100.0, 100.0, 100.0]
        self.collected_total = 0
        self.overlaps = 0
        self.handoffs = 0
        self._clean_bonus_given = False

        base_clusters = [
            (22.0, 20.0, 5),
            (38.0, -10.0, 6),
            (-26.0, 24.0, 5),
            (-34.0, -18.0, 4),
            (6.0, 40.0, 4),
            (4.0, -34.0, 3),
        ]
        self.clusters = []
        for cx, cy, cnt in base_clusters:
            self.clusters.append(
                {
                    "x": cx + r.uniform(-4.5, 4.5),
                    "y": cy + r.uniform(-4.5, 4.5),
                    "rem": cnt,
                    "init": cnt,
                }
            )
        self.total_items = sum(c["rem"] for c in self.clusters)

        # Lossy/delayed comm buffers
        self.comm_queue = []
        self.peer_claims = [{} for _ in range(NUM_AGENTS)]  # rx -> {cid: sender}
        self.peer_pos_belief = [
            {j: (self.pos[j][0], self.pos[j][1], 0.0, 0.0, 0) for j in range(NUM_AGENTS) if j != i}
            for i in range(NUM_AGENTS)
        ]
        self.my_claim = [-1, -1, -1]
        return self._get_obs(), self._get_masks()

    def _predict_peer_xy(self, rx: int, peer: int):
        px, py, vx, vy, ts = self.peer_pos_belief[rx][peer]
        dt = min(3, self.step_count - ts)
        return px + vx * dt, py + vy * dt

    def _get_obs(self):
        obs_all = []
        for i in range(NUM_AGENTS):
            bx, by = self.pos[i]
            vec = [
                bx / 50.0,
                by / 50.0,
                self.load[i] / float(MAX_CAP),
                self.battery[i] / 100.0,
                1.0 if self.load[i] > 0 else 0.0,
            ]
            # Agent ID one-hot (symmetry breaking)
            for k in range(NUM_AGENTS):
                vec.append(1.0 if k == i else 0.0)
            # Dead-reckoned relative peer positions
            for j in range(NUM_AGENTS):
                if j == i:
                    continue
                px, py = self._predict_peer_xy(i, j)
                vec.extend([(px - bx) / 60.0, (py - by) / 60.0])
            # Cluster features
            for cid, cl in enumerate(self.clusters):
                dist = math.hypot(cl["x"] - bx, cl["y"] - by) / 70.0
                rem_f = cl["rem"] / 6.0
                peer_claimed = 1.0 if (cid in self.peer_claims[i] and self.peer_claims[i][cid] != i) else 0.0
                mine = 1.0 if self.my_claim[i] == cid else 0.0
                vec.extend([dist, rem_f, peer_claimed, mine])
            obs_all.append(np.array(vec, dtype=np.float32))
        return obs_all

    def _get_masks(self):
        masks = []
        any_rem = any(c["rem"] > 0 for c in self.clusters)
        for i in range(NUM_AGENTS):
            m = np.zeros(ACT_DIM, dtype=bool)
            if self.load[i] >= MAX_CAP or self.battery[i] <= 20.0 or not any_rem:
                m[6] = True  # Must return to dock
            else:
                for cid, cl in enumerate(self.clusters):
                    if cl["rem"] > 0:
                        m[cid] = True
                if self.load[i] >= 3:
                    m[6] = True
            masks.append(m)
        return masks

    def step(self, actions):
        self.step_count += 1
        rewards = np.zeros(NUM_AGENTS, dtype=np.float32)

        # Deliver delayed comm packets
        still_pending = []
        for deliver_t, sender, mtype, payload in self.comm_queue:
            if deliver_t <= self.step_count:
                for rx in range(NUM_AGENTS):
                    if rx == sender:
                        continue
                    if mtype == "CLAIM":
                        cid = payload
                        # Remove previous claim by this sender
                        self.peer_claims[rx] = {k: v for k, v in self.peer_claims[rx].items() if v != sender}
                        self.peer_claims[rx][cid] = sender
                    elif mtype == "RELEASE":
                        cid = payload
                        if self.peer_claims[rx].get(cid) == sender:
                            self.peer_claims[rx].pop(cid, None)
                    elif mtype == "POSE":
                        self.peer_pos_belief[rx][sender] = payload
            else:
                still_pending.append((deliver_t, sender, mtype, payload))
        self.comm_queue = still_pending

        # Broadcast claims & pose beacons through lossy/delayed channel
        chosen_clusters = {}
        for i, a in enumerate(actions):
            if 0 <= a < NUM_CLUSTERS and self.clusters[a]["rem"] > 0:
                chosen_clusters.setdefault(a, []).append(i)
                # Penalize intentionally picking a peer-claimed cluster when other unclaimed clusters exist
                unclaimed_exist = any(
                    c["rem"] > 0 and cid not in self.peer_claims[i]
                    for cid, c in enumerate(self.clusters)
                )
                if unclaimed_exist and a in self.peer_claims[i] and self.peer_claims[i][a] != i:
                    rewards[i] -= 0.8
                if a != self.my_claim[i]:
                    self.my_claim[i] = a
                    if random.random() >= self.packet_loss:
                        self.comm_queue.append((self.step_count + self.delay_steps, i, "CLAIM", a))
            else:
                if self.my_claim[i] != -1:
                    old_c = self.my_claim[i]
                    self.my_claim[i] = -1
                    if random.random() >= self.packet_loss:
                        self.comm_queue.append((self.step_count + self.delay_steps, i, "RELEASE", old_c))

        # Overlap penalty if multiple boats target the exact same cluster
        for cid, agents_on_cid in chosen_clusters.items():
            if len(agents_on_cid) > 1:
                self.overlaps += (len(agents_on_cid) - 1)
                for i in agents_on_cid:
                    rewards[i] -= 1.25

        # Move boats + dense progress shaping
        for i, a in enumerate(actions):
            bx, by = self.pos[i]
            if 0 <= a < NUM_CLUSTERS:
                tx, ty = self.clusters[a]["x"], self.clusters[a]["y"]
            else:
                tx, ty = self.docks[i]

            prev_dist = math.hypot(tx - bx, ty - by)
            step_d = min(prev_dist, self.speed)
            if prev_dist > 1e-4:
                vx = (tx - bx) / prev_dist * step_d
                vy = (ty - by) / prev_dist * step_d
                bx += vx
                by += vy
            else:
                vx, vy = 0.0, 0.0

            self.pos[i] = [bx, by]
            self.vel[i] = [vx, vy]
            self.battery[i] = max(5.0, self.battery[i] - 0.10 * (step_d / self.speed))

            new_dist = math.hypot(tx - bx, ty - by)
            # Dense progress reward + small step penalty
            rewards[i] += 0.25 * (prev_dist - new_dist) / self.speed - 0.06

            # Broadcast pose heartbeat
            if random.random() >= self.packet_loss:
                self.comm_queue.append(
                    (self.step_count + self.delay_steps, i, "POSE", (bx, by, vx, vy, self.step_count))
                )

            # Dock unload
            if a == 6 and math.hypot(bx - self.docks[i][0], by - self.docks[i][1]) <= self.dock_r:
                if self.load[i] > 0:
                    rewards[i] += 1.6 * self.load[i]
                    self.load[i] = 0
                self.battery[i] = min(100.0, self.battery[i] + 30.0)

            # Pickup plastic
            if 0 <= a < NUM_CLUSTERS and self.load[i] < MAX_CAP:
                cl = self.clusters[a]
                if cl["rem"] > 0 and math.hypot(bx - cl["x"], by - cl["y"]) <= self.pickup_r:
                    cl["rem"] -= 1
                    self.load[i] += 1
                    self.collected_total += 1
                    rewards[i] += 4.0
                    rewards += 0.5  # Cooperative team reward

                    if self.load[i] >= MAX_CAP and cl["rem"] > 0:
                        self.handoffs += 1
                        self.my_claim[i] = -1
                        if random.random() >= self.packet_loss:
                            self.comm_queue.append((self.step_count + self.delay_steps, i, "RELEASE", a))

        all_clean = all(c["rem"] == 0 for c in self.clusters)
        if all_clean and not self._clean_bonus_given:
            rewards += 8.0
            self._clean_bonus_given = True
        all_offloaded = all_clean and all(l == 0 for l in self.load)
        done = all_offloaded or (self.step_count >= self.max_steps)

        return self._get_obs(), self._get_masks(), rewards, done


class MappoActor(nn.Module):
    def __init__(self, obs_dim=OBS_DIM, act_dim=ACT_DIM):
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(obs_dim, 96),
            nn.Tanh(),
            nn.Linear(96, 64),
            nn.Tanh(),
            nn.Linear(64, act_dim),
        )

    def forward(self, obs, mask=None):
        logits = self.net(obs)
        if mask is not None:
            logits = logits.masked_fill(~mask, -1e9)
        return logits


class MappoCritic(nn.Module):
    def __init__(self, state_dim=GLOBAL_STATE_DIM):
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(state_dim, 128),
            nn.Tanh(),
            nn.Linear(128, 64),
            nn.Tanh(),
            nn.Linear(64, 1),
        )

    def forward(self, state):
        return self.net(state).squeeze(-1)


def build_critic_states(obs_list):
    flat = np.concatenate(obs_list, axis=0)
    states = []
    for i in range(NUM_AGENTS):
        oh = np.zeros(NUM_AGENTS, dtype=np.float32)
        oh[i] = 1.0
        states.append(np.concatenate([flat, oh], axis=0))
    return np.stack(states, axis=0)


def train_mappo(episodes: int = 560):
    env = MarineDebrisSwarmEnv(packet_loss=0.15, delay_steps=1, max_steps=100)
    actor = MappoActor()
    critic = MappoCritic()
    opt_a = optim.Adam(actor.parameters(), lr=1.0e-3)
    opt_c = optim.Adam(critic.parameters(), lr=2.0e-3)

    gamma = 0.97
    lam = 0.95
    clip_eps = 0.2
    batch_eps = 4

    reward_curve, collected_curve, overlap_curve, steps_curve = [], [], [], []
    buf_obs, buf_st, buf_mask, buf_act, buf_logp, buf_ret, buf_adv = [], [], [], [], [], [], []
    t0 = time.time()

    for ep in range(1, episodes + 1):
        # Domain randomization over packet loss during training (0% to 30%)
        env.packet_loss = random.choice([0.0, 0.15, 0.15, 0.30])
        obs_list, masks = env.reset()
        ep_obs, ep_st, ep_mask, ep_act, ep_logp, ep_val, ep_rew = [], [], [], [], [], [], []

        done = False
        while not done:
            obs_t = torch.tensor(np.stack(obs_list), dtype=torch.float32)
            mask_t = torch.tensor(np.stack(masks), dtype=torch.bool)
            st_np = build_critic_states(obs_list)
            st_t = torch.tensor(st_np, dtype=torch.float32)

            with torch.no_grad():
                logits = actor(obs_t, mask_t)
                dist = Categorical(logits=logits)
                acts = dist.sample()
                logp = dist.log_prob(acts)
                vals = critic(st_t)

            next_obs, next_masks, rews, done = env.step(acts.tolist())

            ep_obs.append(obs_t.numpy())
            ep_st.append(st_np)
            ep_mask.append(mask_t.numpy())
            ep_act.append(acts.numpy())
            ep_logp.append(logp.numpy())
            ep_val.append(vals.numpy())
            ep_rew.append(rews)
            obs_list, masks = next_obs, next_masks

        T = len(ep_rew)
        vals_arr = np.array(ep_val)
        rews_arr = np.array(ep_rew)
        adv = np.zeros_like(rews_arr)
        last_gae = np.zeros(NUM_AGENTS, dtype=np.float32)
        for t in reversed(range(T)):
            nxt_v = vals_arr[t + 1] if t + 1 < T else np.zeros(NUM_AGENTS, dtype=np.float32)
            delta = rews_arr[t] + gamma * nxt_v - vals_arr[t]
            last_gae = delta + gamma * lam * last_gae
            adv[t] = last_gae
        ret = adv + vals_arr

        buf_obs.append(np.array(ep_obs).reshape(-1, OBS_DIM))
        buf_st.append(np.array(ep_st).reshape(-1, GLOBAL_STATE_DIM))
        buf_mask.append(np.array(ep_mask).reshape(-1, ACT_DIM))
        buf_act.append(np.array(ep_act).reshape(-1))
        buf_logp.append(np.array(ep_logp).reshape(-1))
        buf_ret.append(ret.reshape(-1))
        buf_adv.append(adv.reshape(-1))

        reward_curve.append(float(rews_arr.sum()))
        collected_curve.append(env.collected_total)
        overlap_curve.append(env.overlaps)
        steps_curve.append(env.step_count)

        if ep % batch_eps == 0:
            X_obs = torch.tensor(np.concatenate(buf_obs), dtype=torch.float32)
            X_st = torch.tensor(np.concatenate(buf_st), dtype=torch.float32)
            X_mask = torch.tensor(np.concatenate(buf_mask), dtype=torch.bool)
            X_act = torch.tensor(np.concatenate(buf_act), dtype=torch.long)
            X_old_lp = torch.tensor(np.concatenate(buf_logp), dtype=torch.float32)
            X_ret = torch.tensor(np.concatenate(buf_ret), dtype=torch.float32)
            X_adv = torch.tensor(np.concatenate(buf_adv), dtype=torch.float32)
            X_adv = (X_adv - X_adv.mean()) / (X_adv.std() + 1e-8)

            ent_coef = max(0.005, 0.03 * (1.0 - ep / episodes))
            for _ in range(6):
                logits = actor(X_obs, X_mask)
                dist = Categorical(logits=logits)
                new_lp = dist.log_prob(X_act)
                entropy = dist.entropy().mean()
                ratio = torch.exp(new_lp - X_old_lp)
                s1 = ratio * X_adv
                s2 = torch.clamp(ratio, 1.0 - clip_eps, 1.0 + clip_eps) * X_adv
                loss_a = -torch.min(s1, s2).mean() - ent_coef * entropy

                opt_a.zero_grad()
                loss_a.backward()
                nn.utils.clip_grad_norm_(actor.parameters(), 0.5)
                opt_a.step()

                v_pred = critic(X_st)
                loss_c = ((v_pred - X_ret) ** 2).mean()
                opt_c.zero_grad()
                loss_c.backward()
                nn.utils.clip_grad_norm_(critic.parameters(), 0.5)
                opt_c.step()

            buf_obs.clear(); buf_st.clear(); buf_mask.clear()
            buf_act.clear(); buf_logp.clear(); buf_ret.clear(); buf_adv.clear()

        if ep % 80 == 0 or ep == episodes:
            print(
                f"[MAPPO Ep {ep:3d}/{episodes}] "
                f"AvgRew={np.mean(reward_curve[-80:]):6.1f} | "
                f"Collected={np.mean(collected_curve[-80:]):4.1f}/27 | "
                f"Steps={np.mean(steps_curve[-80:]):5.1f} | "
                f"Overlaps={np.mean(overlap_curve[-80:]):4.1f} | "
                f"Time={time.time()-t0:.1f}s"
            )

    return actor, reward_curve, collected_curve, overlap_curve


def evaluate_policy(policy_name: str, actor, packet_loss: float, n_eps: int = 30):
    env = MarineDebrisSwarmEnv(packet_loss=packet_loss, delay_steps=1 if packet_loss > 0 else 0, max_steps=100)
    rng = random.Random(2000 + int(packet_loss * 100))
    collected_list, steps_list, overlap_list = [], [], []

    for _ in range(n_eps):
        obs_list, masks = env.reset(rng=rng)
        done = False
        while not done:
            if policy_name == "MAPPO":
                with torch.no_grad():
                    obs_t = torch.tensor(np.stack(obs_list), dtype=torch.float32)
                    mask_t = torch.tensor(np.stack(masks), dtype=torch.bool)
                    acts = torch.argmax(actor(obs_t, mask_t), dim=-1).tolist()
            elif policy_name == "Greedy_NoClaim":
                acts = []
                for i in range(NUM_AGENTS):
                    valid = [cid for cid in range(NUM_CLUSTERS) if masks[i][cid]]
                    if not valid:
                        acts.append(6)
                    else:
                        bx, by = env.pos[i]
                        acts.append(min(valid, key=lambda c: math.hypot(env.clusters[c]["x"] - bx, env.clusters[c]["y"] - by)))
            else:
                acts = []
                for i in range(NUM_AGENTS):
                    valid = [a for a in range(ACT_DIM) if masks[i][a]]
                    acts.append(rng.choice(valid))
            obs_list, masks, _, done = env.step(acts)

        collected_list.append(env.collected_total)
        steps_list.append(env.step_count)
        overlap_list.append(env.overlaps)

    return {
        "collection_rate_pct": round(float(np.mean(collected_list)) / 27.0 * 100.0, 1),
        "avg_collected": round(float(np.mean(collected_list)), 2),
        "avg_steps": round(float(np.mean(steps_list)), 1),
        "avg_overlaps": round(float(np.mean(overlap_list)), 2),
    }


def main():
    print("=== Training Communication-Constrained MAPPO v2 (CTDE + Symmetry Breaking + Peer Belief) ===")
    actor, rew_curve, col_curve, ov_curve = train_mappo(episodes=560)

    out_dir = Path("/home/shahid/LOTUSim-generic-scenario/models")
    out_dir.mkdir(parents=True, exist_ok=True)
    weights_path = out_dir / "mappo_actor.pt"
    torch.save(
        {
            "version": "mappo_v2",
            "state_dict": actor.state_dict(),
            "obs_dim": OBS_DIM,
            "act_dim": ACT_DIM,
            "num_clusters": NUM_CLUSTERS,
            "max_cap": MAX_CAP,
        },
        weights_path,
    )
    print(f"Saved trained MAPPO v2 actor weights -> {weights_path}")

    print("\n=== Evaluating Baselines across Packet Loss (0%, 15%, 30%) ===")
    losses = [0.0, 0.15, 0.30]
    results = {}
    for pol in ("Random", "Greedy_NoClaim", "MAPPO"):
        results[pol] = {}
        for pl in losses:
            res = evaluate_policy(pol, actor, packet_loss=pl, n_eps=30)
            results[pol][f"{int(pl*100)}%"] = res
            print(
                f"  {pol:15s} | Loss={int(pl*100):2d}% | "
                f"Collection={res['collection_rate_pct']:5.1f}% ({res['avg_collected']}/27) | "
                f"Steps={res['avg_steps']:5.1f} | Overlaps={res['avg_overlaps']:5.2f}"
            )

    Path("/home/shahid/mappo_benchmark_results.json").write_text(json.dumps(results, indent=2))

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 3, figsize=(15.5, 4.6), dpi=150)

    win = 25
    smooth_r = np.convolve(rew_curve, np.ones(win) / win, mode="valid")
    axes[0].plot(smooth_r, color="#0284c7", linewidth=2)
    axes[0].set_title("MAPPO (CTDE) Training Curve")
    axes[0].set_xlabel("Episode")
    axes[0].set_ylabel("Episode Team Return (25-ep MA)")
    axes[0].grid(alpha=0.3)

    x = np.arange(len(losses))
    w = 0.25
    colors = {"Random": "#94a3b8", "Greedy_NoClaim": "#f59e0b", "MAPPO": "#10b981"}

    for idx, pol in enumerate(("Random", "Greedy_NoClaim", "MAPPO")):
        vals = [results[pol][f"{int(pl*100)}%"]["avg_steps"] for pl in losses]
        axes[1].bar(x + (idx - 1) * w, vals, width=w, label=pol, color=colors[pol])
    axes[1].set_xticks(x)
    axes[1].set_xticklabels(["0% Loss", "15% Loss", "30% Loss"])
    axes[1].set_ylabel("Mission Completion Steps (Lower = Faster)")
    axes[1].set_title("Mission Completion Time vs Packet Loss")
    axes[1].legend()
    axes[1].grid(axis="y", alpha=0.3)

    for idx, pol in enumerate(("Random", "Greedy_NoClaim", "MAPPO")):
        vals = [results[pol][f"{int(pl*100)}%"]["avg_overlaps"] for pl in losses]
        axes[2].bar(x + (idx - 1) * w, vals, width=w, label=pol, color=colors[pol])
    axes[2].set_xticks(x)
    axes[2].set_xticklabels(["0% Loss", "15% Loss", "30% Loss"])
    axes[2].set_ylabel("Redundant Multi-Boat Overlaps")
    axes[2].set_title("Swarm Conflict / Overlap (Lower = Better)")
    axes[2].legend()
    axes[2].grid(axis="y", alpha=0.3)

    plt.tight_layout()
    plot_path = Path("/home/shahid/mappo_benchmark_results.png")
    plt.savefig(plot_path)
    print(f"Saved publication-grade chart -> {plot_path}")


if __name__ == "__main__":
    main()
