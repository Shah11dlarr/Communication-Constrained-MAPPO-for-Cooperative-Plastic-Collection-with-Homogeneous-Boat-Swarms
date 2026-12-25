import json
import random
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class NetworkFilterNode(Node):
    def __init__(self):
        super().__init__("network_filter_node")
        self.declare_parameter("delay_min_ms", 100.0)
        self.declare_parameter("delay_max_ms", 600.0)
        self.declare_parameter("packet_loss_rate", 0.15)

        self.delay_min = float(self.get_parameter("delay_min_ms").value) / 1000.0
        self.delay_max = float(self.get_parameter("delay_max_ms").value) / 1000.0
        self.loss_rate = float(self.get_parameter("packet_loss_rate").value)

        self.queue = []
        self.total_rx = 0
        self.total_delivered = 0
        self.total_dropped = 0
        self.delay_sum_ms = 0.0

        self.sub = self.create_subscription(String, "/swarm/raw_comm", self.on_msg, 100)
        self.cfg_sub = self.create_subscription(String, "/swarm/network_config", self.on_config, 10)
        self.pub = self.create_publisher(String, "/swarm/filtered_comm", 100)
        self.stats_pub = self.create_publisher(String, "/swarm/network_stats", 10)

        self.flush_timer = self.create_timer(0.04, self.flush_queue)
        self.stats_timer = self.create_timer(1.0, self.publish_stats)
        self.get_logger().info(
            f"network_filter_node ready: delay={self.delay_min*1000:.0f}-{self.delay_max*1000:.0f}ms, "
            f"loss={self.loss_rate*100:.1f}%"
        )

    def on_config(self, msg: String):
        try:
            cfg = json.loads(msg.data)
            if "delay_min_ms" in cfg:
                self.delay_min = max(0.0, float(cfg["delay_min_ms"]) / 1000.0)
            if "delay_max_ms" in cfg:
                self.delay_max = max(self.delay_min, float(cfg["delay_max_ms"]) / 1000.0)
            if "packet_loss_rate" in cfg:
                self.loss_rate = max(0.0, min(0.95, float(cfg["packet_loss_rate"])))
            self.get_logger().info(
                f"Updated network profile: delay={self.delay_min*1000:.0f}-{self.delay_max*1000:.0f}ms, "
                f"loss={self.loss_rate*100:.1f}%"
            )
        except Exception as exc:
            self.get_logger().warn(f"Invalid network_config: {exc}")

    def on_msg(self, msg: String):
        self.total_rx += 1
        if random.random() < self.loss_rate:
            self.total_dropped += 1
            return
        delay_s = random.uniform(self.delay_min, max(self.delay_min, self.delay_max))
        self.delay_sum_ms += delay_s * 1000.0
        deliver_at = time.monotonic() + delay_s
        self.queue.append((deliver_at, msg.data))

    def flush_queue(self):
        now = time.monotonic()
        ready = []
        pending = []
        for item in self.queue:
            if item[0] <= now:
                ready.append(item)
            else:
                pending.append(item)
        self.queue = pending

        for _, payload in ready:
            out = String()
            out.data = payload
            self.pub.publish(out)
            self.total_delivered += 1

    def publish_stats(self):
        avg_delay = (
            self.delay_sum_ms / max(1, (self.total_rx - self.total_dropped))
            if self.total_rx > 0
            else 0.0
        )
        effective_loss = (
            (self.total_dropped / self.total_rx) * 100.0 if self.total_rx > 0 else 0.0
        )
        stats = String()
        stats.data = json.dumps(
            {
                "delay_min_ms": round(self.delay_min * 1000.0, 1),
                "delay_max_ms": round(self.delay_max * 1000.0, 1),
                "configured_loss_pct": round(self.loss_rate * 100.0, 1),
                "effective_loss_pct": round(effective_loss, 1),
                "avg_delay_ms": round(avg_delay, 1),
                "total_rx": self.total_rx,
                "total_delivered": self.total_delivered,
                "total_dropped": self.total_dropped,
                "in_flight": len(self.queue),
            }
        )
        self.stats_pub.publish(stats)


def main(args=None):
    rclpy.init(args=args)
    node = NetworkFilterNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
