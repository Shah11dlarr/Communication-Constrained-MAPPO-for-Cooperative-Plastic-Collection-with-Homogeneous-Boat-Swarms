import heapq
import json
import math
import time
from typing import Dict, List, Optional, Tuple

import rclpy
from lotusim_msgs.msg import VesselCmd, VesselCmdArray, VesselPositionArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Header, String
from usv_mappo_swarm.mappo_policy import MappoPolicyRunner


def quat_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class GridAStar:
    """Fast 2D grid A* planner around marine rocks/hazards."""

    def __init__(self, cx: float, cy: float, half_size: float = 68.0, res: float = 4.0):
        self.cx = cx
        self.cy = cy
        self.res = res
        self.min_x = cx - half_size
        self.min_y = cy - half_size
        self.n = int((2.0 * half_size) / res) + 1

    def to_cell(self, x: float, y: float) -> Tuple[int, int]:
        ix = max(0, min(self.n - 1, int(round((x - self.min_x) / self.res))))
        iy = max(0, min(self.n - 1, int(round((y - self.min_y) / self.res))))
        return ix, iy

    def to_world(self, ix: int, iy: int) -> Tuple[float, float]:
        return self.min_x + ix * self.res, self.min_y + iy * self.res

    def plan(
        self,
        start: Tuple[float, float],
        goal: Tuple[float, float],
        obstacles: List[Tuple[float, float, float]],
    ) -> Tuple[float, float]:
        sc = self.to_cell(*start)
        gc = self.to_cell(*goal)
        if sc == gc:
            return goal

        blocked = set()
        for ox, oy, rad in obstacles:
            inflated = rad + 3.5
            r_cells = int(math.ceil(inflated / self.res))
            ocx, ocy = self.to_cell(ox, oy)
            for dx in range(-r_cells, r_cells + 1):
                for dy in range(-r_cells, r_cells + 1):
                    nx, ny = ocx + dx, ocy + dy
                    if 0 <= nx < self.n and 0 <= ny < self.n:
                        wx, wy = self.to_world(nx, ny)
                        if math.hypot(wx - ox, wy - oy) <= inflated:
                            blocked.add((nx, ny))
        blocked.discard(sc)
        blocked.discard(gc)

        open_heap = [(0.0, sc)]
        came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
        g_score: Dict[Tuple[int, int], float] = {sc: 0.0}
        neighbors = [
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414),
        ]

        found = False
        expansions = 0
        while open_heap and expansions < 900:
            _, curr = heapq.heappop(open_heap)
            expansions += 1
            if curr == gc:
                found = True
                break
            for dx, dy, cost in neighbors:
                nxt = (curr[0] + dx, curr[1] + dy)
                if not (0 <= nxt[0] < self.n and 0 <= nxt[1] < self.n) or nxt in blocked:
                    continue
                cand = g_score[curr] + cost
                if cand < g_score.get(nxt, 1e9):
                    g_score[nxt] = cand
                    came_from[nxt] = curr
                    h = math.hypot(gc[0] - nxt[0], gc[1] - nxt[1])
                    heapq.heappush(open_heap, (cand + h, nxt))

        if not found:
            return goal

        path = [gc]
        curr = gc
        while curr in came_from and curr != sc:
            curr = came_from[curr]
            path.append(curr)
        path.reverse()

        # Pick lookahead waypoint ~2 cells (8m) ahead along A* path
        pick_idx = min(2, len(path) - 1)
        if pick_idx == len(path) - 1:
            return goal
        return self.to_world(*path[pick_idx])


class AgentBrain:
    """Decentralized per-boat state machine with local belief table, Claim & Capacity Handoff."""

    def __init__(self, boat_id: str, max_capacity_items: int, sensor_range_m: float):
        self.boat_id = boat_id
        self.max_cap = max_capacity_items
        self.sensor_range = sensor_range_m

        self.pose: Optional[Tuple[float, float, float]] = None
        self.vel: Tuple[float, float] = (0.0, 0.0)
        self.last_pose_ts: float = 0.0
        self.dock_xy: Optional[Tuple[float, float]] = None

        self.state = "SEARCH"  # SEARCH, APPROACH_DEBRIS, ASSIST_HANDOFF, RETURN_DOCK, HOLD
        self.load_items = 0
        self.load_kg = 0.0
        self.total_collected_items = 0
        self.total_collected_kg = 0.0
        self.battery_pct = 100.0
        self.health = "OK"

        self.sector_waypoints: List[Tuple[float, float]] = []
        self.wp_idx = 0

        self.claimed_cluster: Optional[str] = None
        self.target_xy: Optional[Tuple[float, float]] = None
        self.handoff_cluster: Optional[str] = None
        self.handoff_target_xy: Optional[Tuple[float, float]] = None
        self.handoff_retries_left = 0
        self.last_handoff_tx_ts = 0.0
        self.pending_handoff_cluster_out: Optional[str] = None

        # Local belief updated ONLY from /swarm/filtered_comm (delayed & lossy)
        self.neighbor_belief: Dict[str, dict] = {}
        self.reserved_clusters: Dict[str, dict] = {}
        self.incoming_handoffs: Dict[str, dict] = {}

    def init_sector(self, cx: float, cy: float):
        if self.boat_id == "wamv0":
            # North / Center sector
            self.sector_waypoints = [
                (cx - 24.0, cy + 20.0),
                (cx + 22.0, cy + 20.0),
                (cx + 22.0, cy + 38.0),
                (cx - 24.0, cy + 38.0),
            ]
        elif self.boat_id == "wamv1":
            # East sector
            self.sector_waypoints = [
                (cx + 20.0, cy + 16.0),
                (cx + 42.0, cy + 16.0),
                (cx + 42.0, cy - 22.0),
                (cx + 20.0, cy - 22.0),
            ]
        else:
            # South-West sector
            self.sector_waypoints = [
                (cx - 38.0, cy - 12.0),
                (cx - 38.0, cy - 34.0),
                (cx + 10.0, cy - 34.0),
                (cx + 10.0, cy - 12.0),
            ]
        self.wp_idx = 0

    def assign_named_zone(self, zone: str, cx: float, cy: float):
        if zone == "north":
            self.sector_waypoints = [(cx - 25.0, cy + 28.0), (cx + 25.0, cy + 28.0), (cx, cy + 42.0)]
        elif zone == "south":
            self.sector_waypoints = [(cx - 25.0, cy - 28.0), (cx + 25.0, cy - 28.0), (cx, cy - 40.0)]
        elif zone == "east":
            self.sector_waypoints = [(cx + 28.0, cy + 20.0), (cx + 42.0, cy), (cx + 28.0, cy - 22.0)]
        elif zone == "west":
            self.sector_waypoints = [(cx - 28.0, cy + 20.0), (cx - 42.0, cy), (cx - 28.0, cy - 22.0)]
        self.wp_idx = 0
        self.claimed_cluster = None
        self.handoff_cluster = None
        self.state = "SEARCH"

    def predict_neighbor_pos(self, other_id: str, now: float) -> Optional[Tuple[float, float, float]]:
        b = self.neighbor_belief.get(other_id)
        if not b:
            return None
        age = max(0.0, min(6.0, now - b["recv_ts"]))
        px = b["x"] + b["vx"] * age
        py = b["y"] + b["vy"] * age
        return px, py, age


class MappoSwarmNode(Node):
    def __init__(self):
        super().__init__("mappo_node")
        self.declare_parameter("control_hz", 10.0)
        self.declare_parameter("heartbeat_hz", 1.5)
        self.declare_parameter("max_speed", 2.8)
        self.declare_parameter("max_yaw_rate", 0.55)
        self.declare_parameter("k_linear", 0.55)
        self.declare_parameter("k_angular", 1.25)
        self.declare_parameter("max_capacity_items", 4)
        self.declare_parameter("sensor_range_m", 32.0)

        control_hz = float(self.get_parameter("control_hz").value)
        hb_hz = float(self.get_parameter("heartbeat_hz").value)
        self.max_speed = float(self.get_parameter("max_speed").value)
        self.max_yaw_rate = float(self.get_parameter("max_yaw_rate").value)
        self.k_lin = float(self.get_parameter("k_linear").value)
        self.k_ang = float(self.get_parameter("k_angular").value)
        self.max_cap = int(self.get_parameter("max_capacity_items").value)
        self.sensor_range = float(self.get_parameter("sensor_range_m").value)

        self.boat_ids = ["wamv0", "wamv1", "wamv2"]
        self.agents: Dict[str, AgentBrain] = {
            bid: AgentBrain(bid, self.max_cap, self.sensor_range) for bid in self.boat_ids
        }

        self.active_ns: Optional[str] = None
        self.world_state: dict = {}
        self.planner: Optional[GridAStar] = None
        self.sectors_ready = False
        self.comm_events_log: List[dict] = []
        self.last_tick_ts = time.monotonic()

        # Auto-detect active LOTUSim topic namespace
        self.create_subscription(
            VesselPositionArray, "/lotusim/poses", lambda m: self._on_poses(m, "/lotusim"), 10
        )
        self.create_subscription(
            VesselPositionArray, "/defenseScenario/poses", lambda m: self._on_poses(m, "/defenseScenario"), 10
        )
        self.create_subscription(String, "/swarm/world_state", self._on_world_state, 10)
        self.create_subscription(String, "/swarm/pickup_events", self._on_pickup_event, 20)
        self.create_subscription(String, "/swarm/filtered_comm", self._on_filtered_comm, 100)

        self.cmd_pubs = {
            "/lotusim": self.create_publisher(VesselCmdArray, "/lotusim/vessel_cmd_array", 10),
            "/defenseScenario": self.create_publisher(VesselCmdArray, "/defenseScenario/vessel_cmd_array", 10),
        }
        self.raw_comm_pub = self.create_publisher(String, "/swarm/raw_comm", 100)
        self.telemetry_pub = self.create_publisher(String, "/swarm/telemetry", 10)
        self.mappo_policy = MappoPolicyRunner()
        self.policy_mode = "PyTorch MAPPO (CTDE) + A*/APF" if self.mappo_policy.loaded else "Heuristic + A*/APF"
        self.get_logger().info(f"Swarm Decision Engine -> {self.policy_mode}")

        self.ctrl_timer = self.create_timer(1.0 / max(control_hz, 1.0), self._control_tick)
        self.hb_timer = self.create_timer(1.0 / max(hb_hz, 0.5), self._heartbeat_tick)
        self.tel_timer = self.create_timer(0.5, self._publish_telemetry)

        self.get_logger().info(
            "Phase-1 Swarm Coordinator (mappo_node) started: A* + APF + Dead-Reckoning + Claim/Handoff"
        )

    def _send_comm(self, payload: dict):
        payload["tx_ts"] = round(time.time(), 3)
        msg = String()
        msg.data = json.dumps(payload)
        self.raw_comm_pub.publish(msg)

    def _log_comm_event(self, text: str):
        self.comm_events_log.append({"ts": round(time.time(), 2), "msg": text})
        self.comm_events_log = self.comm_events_log[-40:]
        self.get_logger().info(text)

    def _on_poses(self, msg: VesselPositionArray, ns: str):
        now = time.monotonic()
        if self.active_ns is None:
            self.active_ns = ns
            self.get_logger().info(f"Auto-detected active LOTUSim namespace: {ns}")

        for v in getattr(msg, "vessels", []):
            name = getattr(v, "vessel_name", "")
            if name not in self.agents:
                continue
            ag = self.agents[name]
            nx = float(v.pose.position.x)
            ny = float(v.pose.position.y)
            nyaw = quat_to_yaw(v.pose.orientation)

            if ag.pose is not None and ag.last_pose_ts > 0.0:
                dt = max(0.02, now - ag.last_pose_ts)
                vx = max(-5.0, min(5.0, (nx - ag.pose[0]) / dt))
                vy = max(-5.0, min(5.0, (ny - ag.pose[1]) / dt))
                ag.vel = (0.7 * ag.vel[0] + 0.3 * vx, 0.7 * ag.vel[1] + 0.3 * vy)

            ag.pose = (nx, ny, nyaw)
            ag.last_pose_ts = now
            if ag.dock_xy is None:
                ag.dock_xy = (round(nx, 2), round(ny, 2))

        if not self.sectors_ready and all(self.agents[b].pose is not None for b in self.boat_ids):
            cx = sum(self.agents[b].pose[0] for b in self.boat_ids) / len(self.boat_ids)
            cy = sum(self.agents[b].pose[1] for b in self.boat_ids) / len(self.boat_ids)
            self.planner = GridAStar(cx, cy)
            for ag in self.agents.values():
                ag.init_sector(cx, cy)
            self.sectors_ready = True
            self.get_logger().info(
                f"Initialized 3 non-overlapping search sectors around ({cx:.1f}, {cy:.1f})"
            )

    def _on_world_state(self, msg: String):
        try:
            self.world_state = json.loads(msg.data)
        except Exception:
            pass

    def _on_pickup_event(self, msg: String):
        try:
            ev = json.loads(msg.data)
        except Exception:
            return
        bname = ev.get("boat")
        if bname not in self.agents:
            return
        ag = self.agents[bname]
        kg = float(ev.get("weight_kg", 0.15))
        cid = ev.get("cluster_id")

        ag.load_items = min(ag.max_cap, ag.load_items + 1)
        ag.load_kg = round(ag.load_kg + kg, 3)
        ag.total_collected_items += 1
        ag.total_collected_kg = round(ag.total_collected_kg + kg, 3)

        self._send_comm(
            {
                "type": "PICKUP_DONE",
                "sender": bname,
                "cluster_id": cid,
                "item_id": ev.get("item_id"),
                "load_items": ag.load_items,
                "max_cap": ag.max_cap,
            }
        )

        # Check if capacity just became FULL -> immediate HANDOFF!
        if ag.load_items >= ag.max_cap:
            ag.health = "CAPACITY_FULL"
            rem_cluster = self._get_cluster_items(cid) if cid else []
            # Exclude item just picked up in case world_state hasn't refreshed yet
            rem_cluster = [it for it in rem_cluster if it["id"] != ev.get("item_id")]
            if rem_cluster and cid:
                rx = round(sum(i["x"] for i in rem_cluster) / len(rem_cluster), 2)
                ry = round(sum(i["y"] for i in rem_cluster) / len(rem_cluster), 2)
                ag.pending_handoff_cluster_out = cid
                ag.handoff_retries_left = 3
                ag.last_handoff_tx_ts = time.monotonic()
                self._send_comm(
                    {
                        "type": "HANDOFF_REQ",
                        "sender": bname,
                        "cluster_id": cid,
                        "x": rx,
                        "y": ry,
                        "remaining_items": len(rem_cluster),
                    }
                )
                self._log_comm_event(
                    f"[HANDOFF_REQ] {bname} CAPACITY FULL ({ag.load_items}/{ag.max_cap}) at {cid} "
                    f"({rx},{ry}) -> calling nearest boat for {len(rem_cluster)} remaining items!"
                )
            ag.claimed_cluster = None
            ag.handoff_cluster = None
            ag.state = "RETURN_DOCK"

    def _on_filtered_comm(self, msg: String):
        """All inter-boat & master messages arrive ONLY here after Delay + Packet Loss."""
        try:
            pkt = json.loads(msg.data)
        except Exception:
            return

        now = time.monotonic()
        mtype = pkt.get("type", "")
        sender = pkt.get("sender", "")

        for bid, ag in self.agents.items():
            if mtype == "HEARTBEAT" and sender != bid:
                ag.neighbor_belief[sender] = {
                    "x": float(pkt.get("x", 0.0)),
                    "y": float(pkt.get("y", 0.0)),
                    "vx": float(pkt.get("vx", 0.0)),
                    "vy": float(pkt.get("vy", 0.0)),
                    "yaw": float(pkt.get("yaw", 0.0)),
                    "state": pkt.get("state", "SEARCH"),
                    "free_cap": int(pkt.get("free_cap", 0)),
                    "battery": float(pkt.get("battery", 100.0)),
                    "recv_ts": now,
                }

            elif mtype == "CLAIM" and sender != bid:
                cid = pkt.get("cluster_id")
                cx = float(pkt.get("x", 0.0))
                cy = float(pkt.get("y", 0.0))
                sender_dist = float(pkt.get("dist", 999.0))
                if cid:
                    ag.reserved_clusters[cid] = {"owner": sender, "x": cx, "y": cy, "ts": now}
                    # Deterministic tie-breaker if both boats claimed same cluster under delay/loss
                    if ag.claimed_cluster == cid and ag.pose is not None:
                        my_dist = math.hypot(ag.pose[0] - cx, ag.pose[1] - cy)
                        if (sender_dist + 1.0 < my_dist) or (abs(sender_dist - my_dist) <= 1.0 and sender < bid):
                            ag.claimed_cluster = None
                            ag.state = "SEARCH"
                            self._log_comm_event(
                                f"[TIE-BREAK] {bid} yielded {cid} to closer boat {sender}"
                            )

            elif mtype == "HANDOFF_REQ" and sender != bid:
                cid = pkt.get("cluster_id")
                if not cid or ag.pose is None:
                    continue
                ag.reserved_clusters.pop(cid, None)
                if ag.load_items < ag.max_cap and ag.battery_pct > 25.0 and ag.state in ("SEARCH", "APPROACH_DEBRIS"):
                    hx = float(pkt.get("x", 0.0))
                    hy = float(pkt.get("y", 0.0))
                    dist = math.hypot(ag.pose[0] - hx, ag.pose[1] - hy)
                    # Check if another healthy neighbor is clearly closer
                    closer_peer = False
                    for oid, info in ag.neighbor_belief.items():
                        if oid in (bid, sender):
                            continue
                        if info.get("free_cap", 0) > 0 and info.get("battery", 0) > 25.0 and info.get("state") != "RETURN_DOCK":
                            pred = ag.predict_neighbor_pos(oid, now)
                            if pred and math.hypot(pred[0] - hx, pred[1] - hy) + 6.0 < dist:
                                closer_peer = True
                                break
                    if not closer_peer:
                        ag.handoff_cluster = cid
                        ag.handoff_target_xy = (hx, hy)
                        ag.claimed_cluster = cid
                        ag.state = "ASSIST_HANDOFF"
                        self._send_comm(
                            {
                                "type": "HANDOFF_ACK",
                                "sender": bid,
                                "to": sender,
                                "cluster_id": cid,
                                "x": hx,
                                "y": hy,
                                "dist": round(dist, 2),
                            }
                        )
                        self._log_comm_event(
                            f"[HANDOFF_ACK] {bid} accepted handoff for {cid} from {sender} "
                            f"(dist={dist:.1f}m, free_cap={ag.max_cap - ag.load_items})"
                        )

            elif mtype == "HANDOFF_ACK":
                cid = pkt.get("cluster_id")
                if sender != bid and cid:
                    ag.reserved_clusters[cid] = {
                        "owner": sender,
                        "x": float(pkt.get("x", 0.0)),
                        "y": float(pkt.get("y", 0.0)),
                        "ts": now,
                    }
                    if ag.pending_handoff_cluster_out == cid:
                        ag.handoff_retries_left = 0
                        ag.pending_handoff_cluster_out = None
                    # If two boats ACKed same handoff, closer one keeps it
                    if ag.handoff_cluster == cid and ag.pose is not None:
                        my_d = math.hypot(ag.pose[0] - float(pkt.get("x", 0.0)), ag.pose[1] - float(pkt.get("y", 0.0)))
                        if float(pkt.get("dist", 999.0)) + 1.0 < my_d or (
                            abs(float(pkt.get("dist", 999.0)) - my_d) <= 1.0 and sender < bid
                        ):
                            ag.handoff_cluster = None
                            ag.claimed_cluster = None
                            ag.state = "SEARCH"

            elif mtype == "MASTER_CMD":
                target = pkt.get("target_boat", "all")
                if target not in (bid, "all"):
                    continue
                action = pkt.get("action", "resume")
                if action == "hold":
                    ag.state = "HOLD"
                elif action == "return_dock":
                    ag.claimed_cluster = None
                    ag.handoff_cluster = None
                    ag.state = "RETURN_DOCK"
                elif action == "assign_zone" and pkt.get("zone") and self.planner:
                    ag.assign_named_zone(pkt["zone"], self.planner.cx, self.planner.cy)
                elif action == "resume":
                    if ag.state == "HOLD":
                        ag.state = "SEARCH"

    def _heartbeat_tick(self):
        """Each boat broadcasts compact state packet (~1.5 Hz) through Network Filter."""
        now = time.monotonic()
        for bid, ag in self.agents.items():
            if ag.pose is None:
                continue
            self._send_comm(
                {
                    "type": "HEARTBEAT",
                    "sender": bid,
                    "x": round(ag.pose[0], 2),
                    "y": round(ag.pose[1], 2),
                    "vx": round(ag.vel[0], 2),
                    "vy": round(ag.vel[1], 2),
                    "yaw": round(ag.pose[2], 3),
                    "state": ag.state,
                    "free_cap": ag.max_cap - ag.load_items,
                    "battery": round(ag.battery_pct, 1),
                }
            )

            # Retry unacknowledged handoff request under packet loss
            if ag.handoff_retries_left > 0 and ag.pending_handoff_cluster_out:
                if now - ag.last_handoff_tx_ts >= 2.5:
                    rem = self._get_cluster_items(ag.pending_handoff_cluster_out)
                    if rem:
                        rx = round(sum(i["x"] for i in rem) / len(rem), 2)
                        ry = round(sum(i["y"] for i in rem) / len(rem), 2)
                        ag.handoff_retries_left -= 1
                        ag.last_handoff_tx_ts = now
                        self._send_comm(
                            {
                                "type": "HANDOFF_REQ",
                                "sender": bid,
                                "cluster_id": ag.pending_handoff_cluster_out,
                                "x": rx,
                                "y": ry,
                                "remaining_items": len(rem),
                            }
                        )
                    else:
                        ag.handoff_retries_left = 0
                        ag.pending_handoff_cluster_out = None

    def _get_cluster_items(self, cid: str) -> List[dict]:
        return [
            it
            for it in self.world_state.get("remaining_items", [])
            if it.get("cluster_id") == cid and not it.get("collected", False)
        ]

    def _select_goal_for_agent(self, ag: AgentBrain, now: float) -> Optional[Tuple[float, float]]:
        if ag.pose is None:
            return None
        bx, by, _ = ag.pose

        # Expire stale reservations (>22s)
        ag.reserved_clusters = {
            cid: info for cid, info in ag.reserved_clusters.items() if now - info["ts"] < 22.0
        }

        # Battery protection
        if ag.battery_pct <= 20.0 and ag.state != "RETURN_DOCK":
            ag.health = "LOW_BATTERY"
            ag.claimed_cluster = None
            ag.handoff_cluster = None
            ag.state = "RETURN_DOCK"

        if ag.state == "HOLD":
            return None

        if ag.state == "RETURN_DOCK":
            if ag.dock_xy is None:
                return None
            dist_dock = math.hypot(ag.dock_xy[0] - bx, ag.dock_xy[1] - by)
            if dist_dock <= 4.5:
                # Offload collected plastic & recharge
                if ag.load_items > 0:
                    self._log_comm_event(
                        f"[UNLOAD_DONE] {ag.boat_id} offloaded {ag.load_items} items ({ag.load_kg:.2f}kg) at dock"
                    )
                    ag.load_items = 0
                    ag.load_kg = 0.0
                    self._send_comm({"type": "UNLOAD_DONE", "sender": ag.boat_id})
                ag.battery_pct = min(100.0, ag.battery_pct + 1.8)
                if ag.battery_pct >= 85.0:
                    ag.health = "OK"
                    ag.state = "SEARCH"
                return None
            return ag.dock_xy

        # If assisting a handoff or approaching claimed cluster, go to nearest remaining item in that cluster
        active_cid = ag.handoff_cluster or ag.claimed_cluster
        if active_cid:
            rem = self._get_cluster_items(active_cid)
            if rem:
                nearest = min(rem, key=lambda it: math.hypot(it["x"] - bx, it["y"] - by))
                return (float(nearest["x"]), float(nearest["y"]))
            else:
                # Cluster fully cleaned!
                ag.claimed_cluster = None
                ag.handoff_cluster = None
                ag.state = "SEARCH"

        # SEARCH state: Query trained PyTorch MAPPO (CTDE) decentralized actor first
        clusters = self.world_state.get("clusters", [])
        if self.mappo_policy.loaded and clusters:
            clusters_by_id = {cl["cluster_id"]: cl for cl in clusters}
            peer_pred_xy = {}
            for oid in self.boat_ids:
                if oid == ag.boat_id:
                    continue
                pred = ag.predict_neighbor_pos(oid, now)
                if pred is not None:
                    peer_pred_xy[oid] = (pred[0], pred[1])
                elif self.agents[oid].dock_xy is not None:
                    peer_pred_xy[oid] = self.agents[oid].dock_xy
            center_raw = self.world_state.get("center", [0.0, 0.0])
            center_xy = (float(center_raw[0]), float(center_raw[1]))
            act_label, conf = self.mappo_policy.select_action(
                boat_id=ag.boat_id,
                bx=bx,
                by=by,
                load_items=ag.load_items,
                max_cap=ag.max_cap,
                battery_pct=ag.battery_pct,
                center_xy=center_xy,
                peer_pred_xy=peer_pred_xy,
                clusters_by_id=clusters_by_id,
                peer_claimed_cids=set(ag.reserved_clusters.keys()),
                my_claimed_cid=ag.claimed_cluster,
            )
            if act_label == "DOCK" and ag.load_items > 0 and ag.dock_xy is not None:
                ag.state = "RETURN_DOCK"
                self._log_comm_event(f"[MAPPO-CTDE] {ag.boat_id} -> RETURN_DOCK (conf={conf:.2f})")
                return ag.dock_xy
            if act_label in clusters_by_id and act_label not in ag.reserved_clusters:
                cl = clusters_by_id[act_label]
                if cl.get("remaining_count", 0) > 0:
                    dist = math.hypot(cl["x"] - bx, cl["y"] - by)
                    ag.claimed_cluster = act_label
                    ag.state = "APPROACH_DEBRIS"
                    self._send_comm(
                        {
                            "type": "CLAIM",
                            "sender": ag.boat_id,
                            "cluster_id": act_label,
                            "x": cl["x"],
                            "y": cl["y"],
                            "dist": round(dist, 2),
                        }
                    )
                    self._log_comm_event(
                        f"[MAPPO-CTDE] {ag.boat_id} selected {act_label} (conf={conf:.2f}, {cl['remaining_count']} items) -> CLAIM broadcast"
                    )
                    rem = self._get_cluster_items(act_label)
                    if rem:
                        nearest = min(rem, key=lambda it: math.hypot(it["x"] - bx, it["y"] - by))
                        return (float(nearest["x"]), float(nearest["y"]))
                    return (float(cl["x"]), float(cl["y"]))

        # Safety fallback: check if any unreserved cluster is within sensor range
        clusters = self.world_state.get("clusters", [])
        candidates = []
        for cl in clusters:
            cid = cl["cluster_id"]
            if cid in ag.reserved_clusters:
                continue
            d = math.hypot(cl["x"] - bx, cl["y"] - by)
            if d <= ag.sensor_range:
                candidates.append((d, cl))

        if candidates:
            candidates.sort(key=lambda pair: pair[0])
            dist, best = candidates[0]
            cid = best["cluster_id"]
            ag.claimed_cluster = cid
            ag.state = "APPROACH_DEBRIS"
            self._send_comm(
                {
                    "type": "CLAIM",
                    "sender": ag.boat_id,
                    "cluster_id": cid,
                    "x": best["x"],
                    "y": best["y"],
                    "dist": round(dist, 2),
                }
            )
            self._log_comm_event(
                f"[CLAIM] {ag.boat_id} found {cid} at ({best['x']},{best['y']}) "
                f"({best['remaining_count']} items) -> broadcasting DO NOT ENTER to peers"
            )
            rem = self._get_cluster_items(cid)
            if rem:
                nearest = min(rem, key=lambda it: math.hypot(it["x"] - bx, it["y"] - by))
                return (float(nearest["x"]), float(nearest["y"]))
            return (float(best["x"]), float(best["y"]))

        # Otherwise follow assigned non-overlapping sector waypoints
        if ag.sector_waypoints:
            wx, wy = ag.sector_waypoints[ag.wp_idx]
            if math.hypot(wx - bx, wy - by) <= 5.5:
                ag.wp_idx = (ag.wp_idx + 1) % len(ag.sector_waypoints)
                wx, wy = ag.sector_waypoints[ag.wp_idx]
            return (wx, wy)
        return None

    def _compute_kinematic_cmd(
        self,
        ag: AgentBrain,
        goal: Optional[Tuple[float, float]],
        obstacles: List[Tuple[float, float, float]],
        now: float,
    ) -> Tuple[float, float]:
        if ag.pose is None or goal is None:
            return 0.0, 0.0

        bx, by, byaw = ag.pose

        # 1. Global A* lookahead around rocks
        waypoint = self.planner.plan((bx, by), goal, obstacles) if self.planner else goal

        # 2. Attractive vector toward waypoint
        dx = waypoint[0] - bx
        dy = waypoint[1] - by
        dist_goal = math.hypot(goal[0] - bx, goal[1] - by)
        dist_wp = max(0.01, math.hypot(dx, dy))
        vx_des = dx / dist_wp
        vy_des = dy / dist_wp

        # 3. Local APF repulsion from neighbor boats (using Dead-Reckoning belief!)
        for oid in self.boat_ids:
            if oid == ag.boat_id:
                continue
            pred = ag.predict_neighbor_pos(oid, now)
            if pred is None:
                continue
            ox, oy, _ = pred
            rx = bx - ox
            ry = by - oy
            d = math.hypot(rx, ry)
            safe_d = 11.0
            if 0.1 < d < safe_d:
                strength = 1.8 * ((safe_d - d) / safe_d) ** 2
                vx_des += (rx / d) * strength
                vy_des += (ry / d) * strength

        # 4. Local APF repulsion from rocks & fish protection zones
        for ox, oy, rad in obstacles:
            rx = bx - ox
            ry = by - oy
            d = math.hypot(rx, ry)
            safe_d = rad + 5.5
            if 0.1 < d < safe_d:
                strength = 2.2 * ((safe_d - d) / safe_d) ** 2
                vx_des += (rx / d) * strength
                vy_des += (ry / d) * strength

        desired_yaw = math.atan2(vy_des, vx_des)
        yaw_err = wrap_angle(desired_yaw - byaw)
        alignment = max(0.0, math.cos(yaw_err))

        u_cmd = min(self.max_speed, self.k_lin * dist_goal + 0.6) * alignment
        u_cmd = max(0.0, min(self.max_speed, u_cmd))
        w_cmd = max(-self.max_yaw_rate, min(self.max_yaw_rate, self.k_ang * yaw_err))
        return u_cmd, w_cmd

    def _control_tick(self):
        now = time.monotonic()
        dt = max(0.01, min(0.5, now - self.last_tick_ts))
        self.last_tick_ts = now

        if self.active_ns is None:
            self.get_logger().warn(
                "Waiting for WAM-V poses on /lotusim/poses or /defenseScenario/poses...",
                throttle_duration_sec=3.0,
            )
            return

        obstacles = [
            (float(r["x"]), float(r["y"]), float(r.get("radius", 4.0)))
            for r in self.world_state.get("rocks", [])
        ] + [
            (float(f["x"]), float(f["y"]), float(f.get("radius", 3.5)))
            for f in self.world_state.get("fish", [])
        ]

        cmd_array = VesselCmdArray()
        stamp = self.get_clock().now().to_msg()

        for bid in self.boat_ids:
            ag = self.agents[bid]
            if ag.pose is None:
                continue

            goal = self._select_goal_for_agent(ag, now)
            ag.target_xy = goal
            u_cmd, w_cmd = self._compute_kinematic_cmd(ag, goal, obstacles, now)

            # Battery & health update
            if ag.state != "RETURN_DOCK" or goal is not None:
                drain = (0.015 + 0.035 * abs(u_cmd)) * dt
                ag.battery_pct = max(5.0, ag.battery_pct - drain)

            # Comm degradation health flag if no heartbeat from peers for >4s
            stale_peers = [
                oid for oid in self.boat_ids
                if oid != bid and (oid not in ag.neighbor_belief or (now - ag.neighbor_belief[oid]["recv_ts"]) > 4.0)
            ]
            if ag.load_items >= ag.max_cap:
                ag.health = "CAPACITY_FULL"
            elif ag.battery_pct <= 20.0:
                ag.health = "LOW_BATTERY"
            elif len(stale_peers) >= 2:
                ag.health = "COMM_DEGRADED"
            else:
                ag.health = "OK"

            cmd = VesselCmd()
            cmd.header = Header()
            cmd.header.stamp = stamp
            cmd.header.frame_id = "world"
            cmd.vessel_name = bid
            cmd.cmd_string = json.dumps(
                {"u": round(u_cmd, 4), "w": round(w_cmd, 4), "vz": 0.0}
            )
            cmd_array.cmds.append(cmd)

        if cmd_array.cmds:
            self.cmd_pubs[self.active_ns].publish(cmd_array)

    def _publish_telemetry(self):
        now = time.monotonic()
        boats_info = {}
        for bid, ag in self.agents.items():
            # Calculate real-time neighbor tracking accuracy (Dead Reckoning error vs true pose)
            peer_errors = {}
            for oid in self.boat_ids:
                if oid == bid or self.agents[oid].pose is None:
                    continue
                pred = ag.predict_neighbor_pos(oid, now)
                if pred is not None:
                    tx, ty, _ = self.agents[oid].pose
                    peer_errors[oid] = {
                        "pred_xy": [round(pred[0], 2), round(pred[1], 2)],
                        "err_m": round(math.hypot(pred[0] - tx, pred[1] - ty), 2),
                        "age_ms": round(pred[2] * 1000.0, 0),
                    }

            boats_info[bid] = {
                "role": "MASTER" if bid == "wamv0" else "AGENT",
                "pos": [round(ag.pose[0], 2), round(ag.pose[1], 2)] if ag.pose else [0.0, 0.0],
                "yaw_deg": round(math.degrees(ag.pose[2]), 1) if ag.pose else 0.0,
                "speed_mps": round(math.hypot(ag.vel[0], ag.vel[1]), 2),
                "state": ag.state,
                "load_items": ag.load_items,
                "max_cap_items": ag.max_cap,
                "load_kg": ag.load_kg,
                "total_collected_items": ag.total_collected_items,
                "total_collected_kg": ag.total_collected_kg,
                "battery_pct": round(ag.battery_pct, 1),
                "health": ag.health,
                "claimed_cluster": ag.claimed_cluster,
                "handoff_cluster": ag.handoff_cluster,
                "target_xy": [round(ag.target_xy[0], 2), round(ag.target_xy[1], 2)] if ag.target_xy else None,
                "dock_xy": list(ag.dock_xy) if ag.dock_xy else None,
                "neighbor_tracking": peer_errors,
            }

        msg = String()
        msg.data = json.dumps(
            {
                "active_ns": self.active_ns,
                "policy_mode": self.policy_mode,
                "boats": boats_info,
                "comm_events": self.comm_events_log[-15:],
                "ts": round(time.time(), 2),
            }
        )
        self.telemetry_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MappoSwarmNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
