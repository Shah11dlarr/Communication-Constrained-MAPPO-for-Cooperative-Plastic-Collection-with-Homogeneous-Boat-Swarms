import json
import math
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class DebrisExecutorNode(Node):
    def __init__(self):
        super().__init__("debris_executor_node")
        self.declare_parameter("boat_name", "wamv1")
        self.declare_parameter("avoid_gain_deg", 18.0)
        self.declare_parameter("pickup_cycle_sec", 5.0)

        self.boat_name = self.get_parameter("boat_name").get_parameter_value().string_value
        self.avoid_gain_deg = self.get_parameter("avoid_gain_deg").get_parameter_value().double_value
        pickup_sec = self.get_parameter("pickup_cycle_sec").get_parameter_value().double_value

        self.mode = "idle"
        self.target_xy = (0.0, 0.0)
        self.avoid_steer_deg = 0.0
        self.hazard_count = 0
        self.fish_count = 0
        self.collected_count = 0

        self.create_subscription(String, f"/{self.boat_name}/detections", self._on_detections, 10)
        self.create_subscription(String, "/swarm/task_cmd", self._on_task_cmd, 10)

        self.nav_pub = self.create_publisher(String, f"/{self.boat_name}/swarm_nav_goal", 10)
        self.done_pub = self.create_publisher(String, "/swarm/pickup_complete", 10)

        self.timer = self.create_timer(max(pickup_sec, 1.0), self._exec_tick)
        self.get_logger().info(f"debris_executor_node ready for {self.boat_name}")

    def _on_detections(self, msg: String):
        try:
            payload = json.loads(msg.data)
            dets = payload.get("detections", [])
        except Exception:
            return

        rocks = [d for d in dets if d.get("class") == "rock" or d.get("policy") == "avoid"]
        fish = [d for d in dets if d.get("class") == "fish" or d.get("policy") == "protect"]
        self.hazard_count = len(rocks)
        self.fish_count = len(fish)

        # Steer away from rocks/fish based on bounding box horizontal center (0..640)
        steer = 0.0
        for item in rocks + fish:
            bbox = item.get("bbox", [320, 240, 340, 260])
            cx = 0.5 * (bbox[0] + bbox[2])
            if cx < 320.0:
                steer += self.avoid_gain_deg
            else:
                steer -= self.avoid_gain_deg
        self.avoid_steer_deg = max(-45.0, min(45.0, round(steer, 1)))

    def _on_task_cmd(self, msg: String):
        try:
            cmd = json.loads(msg.data)
        except Exception:
            return
        if cmd.get("target_boat") not in (self.boat_name, "all"):
            return

        self.mode = cmd.get("action", self.mode)
        if "x" in cmd and "y" in cmd:
            self.target_xy = (float(cmd["x"]), float(cmd["y"]))

        nav_msg = String()
        nav_msg.data = json.dumps(
            {
                "boat_name": self.boat_name,
                "mode": self.mode,
                "goal_x": self.target_xy[0],
                "goal_y": self.target_xy[1],
                "avoid_steer_deg": self.avoid_steer_deg,
                "hazards_detected": self.hazard_count,
                "fish_protected": self.fish_count,
            }
        )
        self.nav_pub.publish(nav_msg)

    def _exec_tick(self):
        if self.mode in ("collect", "assist"):
            self.collected_count += 1
            done_msg = String()
            done_msg.data = json.dumps(
                {
                    "boat_name": self.boat_name,
                    "mode": self.mode,
                    "collected_batches": self.collected_count,
                    "avoid_steer_deg": self.avoid_steer_deg,
                }
            )
            self.done_pub.publish(done_msg)


def main(args=None):
    rclpy.init(args=args)
    node = DebrisExecutorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
