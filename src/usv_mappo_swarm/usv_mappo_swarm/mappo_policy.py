import math
import os
from pathlib import Path
from typing import Dict, Optional, Tuple

os.environ.setdefault("CUDA_VISIBLE_DEVICES", "")

import numpy as np
import torch
import torch.nn as nn

CLUSTER_ORDER = ["C1", "C2", "C3", "C4", "C5", "C6"]
BOAT_ORDER = ["wamv0", "wamv1", "wamv2"]


class _MappoActorNet(nn.Module):
    def __init__(self, obs_dim: int = 36, act_dim: int = 7):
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


class MappoPolicyRunner:
    """Decentralized MAPPO (CTDE) Actor wrapper for real-time ROS 2 execution."""

    def __init__(self, weights_path: str = "/home/shahid/LOTUSim-generic-scenario/models/mappo_actor.pt"):
        self.loaded = False
        self.weights_path = weights_path
        self.model = None
        p = Path(weights_path)
        if p.exists():
            ckpt = torch.load(str(p), map_location="cpu", weights_only=False)
            obs_dim = int(ckpt.get("obs_dim", 36))
            act_dim = int(ckpt.get("act_dim", 7))
            self.model = _MappoActorNet(obs_dim=obs_dim, act_dim=act_dim)
            self.model.load_state_dict(ckpt["state_dict"])
            self.model.eval()
            self.loaded = True

    def select_action(
        self,
        boat_id: str,
        bx: float,
        by: float,
        load_items: int,
        max_cap: int,
        battery_pct: float,
        center_xy: Tuple[float, float],
        peer_pred_xy: Dict[str, Tuple[float, float]],
        clusters_by_id: Dict[str, dict],
        peer_claimed_cids: set,
        my_claimed_cid: Optional[str],
    ) -> Tuple[str, float]:
        if not self.loaded or self.model is None:
            return "NONE", 0.0

        cx, cy = center_xy
        rel_x = bx - cx
        rel_y = by - cy
        agent_idx = BOAT_ORDER.index(boat_id) if boat_id in BOAT_ORDER else 0

        vec = [
            rel_x / 50.0,
            rel_y / 50.0,
            load_items / float(max(1, max_cap)),
            battery_pct / 100.0,
            1.0 if load_items > 0 else 0.0,
        ]
        for k in range(3):
            vec.append(1.0 if k == agent_idx else 0.0)

        for other in BOAT_ORDER:
            if other == boat_id:
                continue
            px, py = peer_pred_xy.get(other, (bx, by))
            vec.extend([(px - bx) / 60.0, (py - by) / 60.0])

        mask = np.zeros(7, dtype=bool)
        any_rem = False
        for idx, cid in enumerate(CLUSTER_ORDER):
            cl = clusters_by_id.get(cid)
            if cl and cl.get("remaining_count", 0) > 0:
                any_rem = True
                dist = math.hypot(cl["x"] - bx, cl["y"] - by) / 70.0
                rem_f = cl["remaining_count"] / 6.0
                p_claim = 1.0 if cid in peer_claimed_cids else 0.0
                mine = 1.0 if my_claimed_cid == cid else 0.0
                vec.extend([dist, rem_f, p_claim, mine])
                if load_items < max_cap and battery_pct > 20.0:
                    mask[idx] = True
            else:
                vec.extend([2.0, 0.0, 0.0, 0.0])

        if load_items >= max_cap or battery_pct <= 20.0 or not any_rem:
            mask[:] = False
            mask[6] = True
        elif load_items >= 3:
            mask[6] = True

        obs_t = torch.tensor(vec, dtype=torch.float32).unsqueeze(0)
        mask_t = torch.tensor(mask, dtype=torch.bool).unsqueeze(0)
        with torch.no_grad():
            logits = self.model(obs_t, mask_t)
            probs = torch.softmax(logits, dim=-1).squeeze(0)
            act_idx = int(torch.argmax(probs).item())
            conf = float(probs[act_idx].item())

        if act_idx == 6:
            return "DOCK", round(conf, 3)
        return CLUSTER_ORDER[act_idx], round(conf, 3)
