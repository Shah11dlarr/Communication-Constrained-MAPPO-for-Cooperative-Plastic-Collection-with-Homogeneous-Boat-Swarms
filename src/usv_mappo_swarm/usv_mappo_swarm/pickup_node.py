import json
import math
import random
import time

import rclpy
from lotusim_msgs.msg import VesselPositionArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class ProximityPickupNode(Node):
    def __init__(self):
        super().__init__("pickup_node")
        self.declare_parameter("pickup_radius_m", 2.8)
        self.declare_parameter("max_capacity_items", 4)
        self.declare_parameter("default_center_x", -2000.0)
        self.declare_parameter("default_center_y", -1535.0)

        self.radius = float(self.get_parameter("pickup_radius_m").value)
        self.max_cap = int(self.get_parameter("max_capacity_items").value)
        self.center_xy = None
        self.wave_num = 0

        self.items = []
        self.rocks = []
        self.fish = []
        self.collected_count = 0
        self.collected_kg = 0.0
        self.boat_loads = {"wamv0": 0, "wamv1": 0, "wamv2": 0}
        self.world_initialized = False

        self.create_subscription(VesselPositionArray, "/lotusim/poses", self.on_poses, 10)
        self.create_subscription(VesselPositionArray, "/defenseScenario/poses", self.on_poses, 10)
        self.create_subscription(String, "/swarm/telemetry", self.on_telemetry, 10)
        self.create_subscription(String, "/swarm/world_cmd", self.on_world_cmd, 10)

        self.event_pub = self.create_publisher(String, "/swarm/pickup_events", 20)
        self.world_pub = self.create_publisher(String, "/swarm/world_state", 10)
        self.timer = self.create_timer(0.5, self.publish_world_state)

        self.get_logger().info(
            f"pickup_node ready (radius={self.radius}m, max_cap={self.max_cap} items)"
        )

    def _init_world(self, cx: float, cy: float, jitter: float = 0.0):
        self.wave_num += 1
        self.center_xy = (round(cx, 2), round(cy, 2))
        rng = random.Random(int(time.time()) + self.wave_num * 97)
        jx = lambda: rng.uniform(-jitter, jitter) if jitter > 0 else 0.0

        cluster_specs = [
            ("C1", cx + 22.0 + jx(), cy + 20.0 + jx(), [
                ("plastic_bottle", 0.20, 0.0, 0.0),
                ("plastic_bag", 0.10, 2.2, 1.4),
                ("plastic_wrapper", 0.06, -1.8, 2.1),
                ("plastic_bottle", 0.18, 2.8, -1.6),
                ("plastic_bag", 0.12, -2.5, -1.5),
            ]),
            ("C2", cx + 38.0 + jx(), cy - 10.0 + jx(), [
                ("plastic_bottle", 0.22, 0.0, 0.0),
                ("plastic_wrapper", 0.07, 2.0, 1.8),
                ("plastic_bag", 0.11, -2.1, 1.5),
                ("plastic_bottle", 0.19, 1.6, -2.2),
                ("plastic_wrapper", 0.08, -2.4, -1.9),
                ("plastic_bag", 0.12, 3.4, 0.4),
            ]),
            ("C3", cx - 26.0 + jx(), cy + 24.0 + jx(), [
                ("plastic_bag", 0.12, 0.0, 0.0),
                ("plastic_bottle", 0.20, 2.4, 1.2),
                ("plastic_wrapper", 0.06, -2.0, 2.0),
                ("plastic_bottle", 0.17, 1.8, -2.1),
                ("plastic_bag", 0.10, -2.2, -1.6),
            ]),
            ("C4", cx - 34.0 + jx(), cy - 18.0 + jx(), [
                ("plastic_bottle", 0.21, 0.0, 0.0),
                ("plastic_bag", 0.11, 2.3, 1.6),
                ("plastic_wrapper", 0.07, -1.9, 1.8),
                ("plastic_bottle", 0.18, 2.1, -1.8),
            ]),
            ("C5", cx + 6.0 + jx(), cy + 40.0 + jx(), [
                ("plastic_wrapper", 0.08, 0.0, 0.0),
                ("plastic_bottle", 0.20, 2.2, -1.4),
                ("plastic_bag", 0.12, -2.2, -1.5),
                ("plastic_bottle", 0.19, 0.4, 2.6),
            ]),
            ("C6", cx + 4.0 + jx(), cy - 34.0 + jx(), [
                ("plastic_bag", 0.11, 0.0, 0.0),
                ("plastic_bottle", 0.20, 2.0, 1.5),
                ("plastic_wrapper", 0.07, -2.1, 1.4),
            ]),
        ]

        self.items = []
        self.collected_count = 0
        self.collected_kg = 0.0
        idx = 1
        for cid, bx, by, offsets in cluster_specs:
            for dtype, kg, dx, dy in offsets:
                self.items.append(
                    {
                        "id": f"w{self.wave_num}_debris_{idx:02d}",
                        "cluster_id": cid,
                        "type": dtype,
                        "weight_kg": kg,
                        "x": round(bx + dx, 2),
                        "y": round(by + dy, 2),
                        "collected": False,
                        "collected_by": None,
                    }
                )
                idx += 1

        if not self.rocks:
            self.rocks = [
                {"id": "rock_1", "x": round(cx + 12.0, 2), "y": round(cy + 10.0, 2), "radius": 4.0},
                {"id": "rock_2", "x": round(cx - 14.0, 2), "y": round(cy + 8.0, 2), "radius": 4.0},
                {"id": "rock_3", "x": round(cx + 8.0, 2), "y": round(cy - 18.0, 2), "radius": 4.0},
            ]
        if not self.fish:
            self.fish = [
                {"id": "fish_1", "x": round(cx - 18.0, 2), "y": round(cy - 8.0, 2), "radius": 3.5},
                {"id": "fish_2", "x": round(cx + 26.0, 2), "y": round(cy + 4.0, 2), "radius": 3.5},
            ]

        self.world_initialized = True
        self.get_logger().info(
            f"[WAVE {self.wave_num}] Spawned {len(self.items)} floating plastic items around ({cx:.1f}, {cy:.1f})"
        )

    def on_world_cmd(self, msg: String):
        try:
            cmd = json.loads(msg.data)
            if cmd.get("action") == "respawn" and self.center_xy is not None:
                self._init_world(self.center_xy[0], self.center_xy[1], jitter=4.5)
        except Exception:
            pass

    def on_telemetry(self, msg: String):
        try:
            data = json.loads(msg.data)
            for name, info in data.get("boats", {}).items():
                self.boat_loads[name] = int(info.get("load_items", 0))
        except Exception:
            pass

    def on_poses(self, msg: VesselPositionArray):
        wamvs = [v for v in getattr(msg, "vessels", []) if getattr(v, "vessel_name", "").startswith("wamv")]
        if not wamvs:
            return

        if not self.world_initialized:
            cx = sum(float(v.pose.position.x) for v in wamvs) / len(wamvs)
            cy = sum(float(v.pose.position.y) for v in wamvs) / len(wamvs)
            self._init_world(cx, cy, jitter=0.0)

        for item in self.items:
            if item["collected"]:
                continue
            for v in wamvs:
                bname = v.vessel_name
                if self.boat_loads.get(bname, 0) >= self.max_cap:
                    continue
                vx = float(v.pose.position.x)
                vy = float(v.pose.position.y)
                dist = math.hypot(vx - item["x"], vy - item["y"])
                if dist <= self.radius:
                    item["collected"] = True
                    item["collected_by"] = bname
                    self.boat_loads[bname] = self.boat_loads.get(bname, 0) + 1
                    self.collected_count += 1
                    self.collected_kg = round(self.collected_kg + item["weight_kg"], 3)

                    ev = String()
                    ev.data = json.dumps(
                        {
                            "event": "PICKUP",
                            "boat": bname,
                            "item_id": item["id"],
                            "cluster_id": item["cluster_id"],
                            "type": item["type"],
                            "weight_kg": item["weight_kg"],
                            "x": item["x"],
                            "y": item["y"],
                            "dist_m": round(dist, 2),
                            "total_collected": self.collected_count,
                            "total_items": len(self.items),
                            "ts": round(time.time(), 2),
                        }
                    )
                    self.event_pub.publish(ev)
                    self.get_logger().info(
                        f"[PICKUP] {bname} collected {item['id']} ({item['type']}, {item['cluster_id']}) "
                        f"at dist={dist:.2f}m | total={self.collected_count}/{len(self.items)}"
                    )
                    break

    def publish_world_state(self):
        if not self.world_initialized:
            return
        remaining = [it for it in self.items if not it["collected"]]
        clusters = {}
        for it in remaining:
            clusters.setdefault(it["cluster_id"], []).append(it)

        cluster_summary = [
            {
                "cluster_id": cid,
                "x": round(sum(i["x"] for i in clist) / len(clist), 2),
                "y": round(sum(i["y"] for i in clist) / len(clist), 2),
                "remaining_count": len(clist),
                "remaining_kg": round(sum(i["weight_kg"] for i in clist), 3),
            }
            for cid, clist in clusters.items()
        ]

        msg = String()
        msg.data = json.dumps(
            {
                "wave": self.wave_num,
                "center": list(self.center_xy),
                "total_items": len(self.items),
                "collected_count": self.collected_count,
                "collected_kg": self.collected_kg,
                "remaining_items": remaining,
                "clusters": cluster_summary,
                "rocks": self.rocks,
                "fish": self.fish,
                "ts": round(time.time(), 2),
            }
        )
        self.world_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ProximityPickupNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
