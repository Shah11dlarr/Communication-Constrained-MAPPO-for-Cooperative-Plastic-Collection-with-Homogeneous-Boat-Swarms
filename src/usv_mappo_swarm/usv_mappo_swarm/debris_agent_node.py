import json
import rclpy
from lotusim_msgs.msg import VesselPositionArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class DebrisAgentNode(Node):
    def __init__(self):
        super().__init__("debris_agent_node")
        self.declare_parameter("boat_name", "wamv1")
        self.declare_parameter("master_name", "wamv0")
        self.declare_parameter("max_capacity_kg", 10.0)
        self.declare_parameter("current_load_kg", 1.5)
        self.declare_parameter("report_interval_sec", 4.0)

        self.boat_name = self.get_parameter("boat_name").get_parameter_value().string_value
        self.master_name = self.get_parameter("master_name").get_parameter_value().string_value
        self.max_cap_kg = self.get_parameter("max_capacity_kg").get_parameter_value().double_value
        self.cur_load_kg = self.get_parameter("current_load_kg").get_parameter_value().double_value
        report_sec = self.get_parameter("report_interval_sec").get_parameter_value().double_value

        self.pose_xy = (0.0, 0.0)
        self.last_collect_items = 0
        self.last_collect_kg = 0.0
        self.last_debris_type = "none"
        self.active_task = "idle"

        self.create_subscription(String, f"/{self.boat_name}/detections", self._on_detections, 10)
        self.create_subscription(VesselPositionArray, "/defenseScenario/poses", self._on_poses, 10)
        self.create_subscription(String, "/swarm/capacity_request", self._on_cap_request, 10)
        self.create_subscription(String, "/swarm/task_cmd", self._on_task_cmd, 10)

        self.report_pub = self.create_publisher(String, "/swarm/debris_report", 10)
        self.cap_resp_pub = self.create_publisher(String, "/swarm/capacity_response", 10)

        self.timer = self.create_timer(max(report_sec, 1.0), self._report_tick)
        self.get_logger().info(
            f"debris_agent_node ready for {self.boat_name} (load={self.cur_load_kg}/{self.max_cap_kg} kg)"
        )

    def _on_poses(self, msg: VesselPositionArray):
        for v in getattr(msg, "vessels", []):
            if getattr(v, "vessel_name", "") == self.boat_name:
                pos = getattr(getattr(v, "pose", None), "position", None)
                if pos is not None:
                    self.pose_xy = (float(getattr(pos, "x", 0.0)), float(getattr(pos, "y", 0.0)))
                break

    def _on_detections(self, msg: String):
        try:
            payload = json.loads(msg.data)
            dets = payload.get("detections", [])
            collectibles = [d for d in dets if d.get("policy") == "collect"]
            self.last_collect_items = len(collectibles)
            self.last_collect_kg = round(
                sum(float(d.get("est_weight_kg", 0.1)) for d in collectibles), 3
            )
            if collectibles:
                self.last_debris_type = collectibles[0].get("class", "debris")
        except Exception:
            pass

    def _report_tick(self):
        if self.last_collect_items <= 0:
            return
        if self.active_task == "assist":
            self.active_task = "idle"
        msg = String()
        msg.data = json.dumps(
            {
                "agent_id": self.boat_name,
                "master_id": self.master_name,
                "x": round(self.pose_xy[0], 2),
                "y": round(self.pose_xy[1], 2),
                "debris_type": self.last_debris_type,
                "est_items": self.last_collect_items,
                "est_weight_kg": self.last_collect_kg,
            }
        )
        self.report_pub.publish(msg)

    def _on_cap_request(self, msg: String):
        try:
            req = json.loads(msg.data)
        except Exception:
            return
        if req.get("agent_id") != self.boat_name:
            return

        req_kg = float(req.get("est_weight_kg", self.last_collect_kg))
        rem_kg = max(0.0, round(self.max_cap_kg - self.cur_load_kg, 3))
        can_solo = (req_kg <= rem_kg) and (self.active_task in ("idle", "collect", "assist"))
        est_pickup_sec = round(max(4.0, req_kg * 12.0), 1)

        resp = String()
        resp.data = json.dumps(
            {
                "agent_id": self.boat_name,
                "target_x": req.get("target_x", self.pose_xy[0]),
                "target_y": req.get("target_y", self.pose_xy[1]),
                "est_items": req.get("est_items", self.last_collect_items),
                "est_weight_kg": req_kg,
                "remaining_capacity_kg": rem_kg,
                "can_collect_solo": can_solo,
                "est_pickup_time_sec": est_pickup_sec,
                "reason": (
                    f"Solo feasible ({req_kg}kg <= {rem_kg}kg free capacity)"
                    if can_solo
                    else f"Needs assist/split ({req_kg}kg vs {rem_kg}kg free capacity)"
                ),
            }
        )
        self.cap_resp_pub.publish(resp)

    def _on_task_cmd(self, msg: String):
        try:
            cmd = json.loads(msg.data)
        except Exception:
            return
        if cmd.get("target_boat") in (self.boat_name, "all"):
            self.active_task = cmd.get("action", self.active_task)
            if self.active_task == "collect":
                added = float(cmd.get("est_weight_kg", 0.0))
                self.cur_load_kg = min(self.max_cap_kg, round(self.cur_load_kg + added, 3))
            elif self.active_task in ("return_base", "offload"):
                self.cur_load_kg = 0.0
            self.get_logger().info(f"[{self.boat_name}] Task updated -> {self.active_task}")


def main(args=None):
    rclpy.init(args=args)
    node = DebrisAgentNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
