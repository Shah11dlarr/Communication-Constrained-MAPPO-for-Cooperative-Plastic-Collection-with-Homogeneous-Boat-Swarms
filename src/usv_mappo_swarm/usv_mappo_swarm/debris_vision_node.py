import json
import math
import os
import random
import time
from pathlib import Path

os.environ["CUDA_VISIBLE_DEVICES"] = ""

import cv2
import numpy as np
import rclpy
from lotusim_msgs.msg import VesselPositionArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from ultralytics import YOLO

from usv_mappo_swarm.marine_renderer import draw_marine_object, render_water_bg


def quat_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


ACTION_STYLE = {
    "plastic_bottle": ("COLLECT", (60, 230, 80)),
    "plastic_bag": ("COLLECT", (40, 225, 250)),
    "plastic_wrapper": ("COLLECT", (235, 110, 255)),
    "rock": ("AVOID", (60, 60, 255)),
    "fish": ("PROTECT", (230, 120, 220)),
}


class DebrisVisionNode(Node):
    def __init__(self):
        super().__init__("debris_vision_node")
        self.declare_parameter(
            "weights_path", "/home/shahid/LOTUSim-generic-scenario/models/marine_debris_yolov8n.pt"
        )
        self.declare_parameter("conf_thresh", 0.35)

        wpath = str(self.get_parameter("weights_path").value)
        self.conf_thresh = float(self.get_parameter("conf_thresh").value)
        if not Path(wpath).exists():
            wpath = "/home/shahid/LOTUSim-generic-scenario/yolov8n.pt"

        self.model = YOLO(wpath)
        self.boat_ids = ["wamv0", "wamv1", "wamv2"]
        self.poses = {}
        self.world = {}
        self.rr_idx = 0
        self.vision_summary = {}

        self.create_subscription(VesselPositionArray, "/lotusim/poses", self._on_poses, 10)
        self.create_subscription(VesselPositionArray, "/defenseScenario/poses", self._on_poses, 10)
        self.create_subscription(String, "/swarm/world_state", self._on_world, 10)

        self.img_pubs = {b: self.create_publisher(Image, f"/{b}/viz_image", 5) for b in self.boat_ids}
        self.det_pubs = {b: self.create_publisher(String, f"/{b}/detections", 10) for b in self.boat_ids}
        self.summary_pub = self.create_publisher(String, "/swarm/vision_summary", 10)

        self.timer = self.create_timer(0.22, self._tick)
        self.get_logger().info(f"Phase-3 YOLOv8 Marine Vision Node active (weights={Path(wpath).name})")

    def _on_poses(self, msg: VesselPositionArray):
        for v in getattr(msg, "vessels", []):
            name = getattr(v, "vessel_name", "")
            if name in self.boat_ids:
                self.poses[name] = (
                    float(v.pose.position.x),
                    float(v.pose.position.y),
                    quat_to_yaw(v.pose.orientation),
                )

    def _on_world(self, msg: String):
        try:
            self.world = json.loads(msg.data)
        except Exception:
            pass

    def _render_bow_frame(self, boat_id: str):
        w, h = 320, 240
        seed = (hash(boat_id) + int(time.time() * 2)) & 0xFFFF
        rng = random.Random(seed)
        frame, horizon = render_water_bg(w, h, rng=rng, wave_phase=time.time() * 1.8)

        if boat_id not in self.poses:
            cv2.putText(frame, f"{boat_id.upper()} waiting for pose...", (18, 120),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
            return frame

        bx, by, yaw = self.poses[boat_id]
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)

        objs = []
        for it in self.world.get("remaining_items", []):
            objs.append((it["type"], float(it["x"]), float(it["y"]), it["id"]))
        for r in self.world.get("rocks", []):
            objs.append(("rock", float(r["x"]), float(r["y"]), r["id"]))
        for f in self.world.get("fish", []):
            objs.append(("fish", float(f["x"]), float(f["y"]), f["id"]))

        visible = []
        for cls_name, ox, oy, oid in objs:
            dx = ox - bx
            dy = oy - by
            fwd = dx * cos_y + dy * sin_y
            lat = -dx * sin_y + dy * cos_y
            if 1.5 <= fwd <= 55.0 and abs(lat) <= fwd * 1.05:
                visible.append((fwd, lat, cls_name, oid))

        visible.sort(key=lambda t: t[0], reverse=True)
        obj_rng = random.Random(42)
        for fwd, lat, cls_name, _ in visible[:10]:
            u = int(w * 0.5 - (lat / (fwd * 1.05)) * (w * 0.48))
            depth_norm = min(1.0, (fwd - 1.5) / 53.5)
            v = int(horizon + 14 + ((1.0 - depth_norm) ** 1.35) * (h - horizon - 30))
            scale = 11.0 + ((v - horizon) / float(max(1, h - horizon))) * 24.0
            if cls_name == "rock":
                scale *= 1.25
            draw_marine_object(
                frame, cls_name, max(16, min(w - 16, u)), max(horizon + 12, min(h - 16, v)), scale, rng=obj_rng
            )

        return frame

    def _tick(self):
        boat_id = self.boat_ids[self.rr_idx % len(self.boat_ids)]
        self.rr_idx += 1

        frame = self._render_bow_frame(boat_id)
        res = self.model.predict(frame, imgsz=320, conf=self.conf_thresh, device="cpu", verbose=False)[0]
        dets = []
        counts = {"plastic": 0, "rock": 0, "fish": 0}

        if res.boxes is not None and len(res.boxes) > 0:
            for box in res.boxes:
                cls_id = int(box.cls[0].item())
                cls_name = res.names.get(cls_id, str(cls_id))
                conf = float(box.conf[0].item())
                x1, y1, x2, y2 = [int(v) for v in box.xyxy[0].tolist()]
                action, color = ACTION_STYLE.get(cls_name, ("INFO", (200, 200, 200)))

                if cls_name.startswith("plastic"):
                    counts["plastic"] += 1
                elif cls_name == "rock":
                    counts["rock"] += 1
                elif cls_name == "fish":
                    counts["fish"] += 1

                cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
                lbl = f"{cls_name.replace('plastic_', '')} {conf:.2f} [{action}]"
                cv2.rectangle(frame, (x1, max(0, y1 - 15)), (min(319, x1 + len(lbl) * 6 + 4), y1), color, -1)
                cv2.putText(frame, lbl, (x1 + 2, max(11, y1 - 4)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.34, (10, 10, 10), 1, cv2.LINE_AA)

                dets.append({
                    "class": cls_name,
                    "action": action,
                    "conf": round(conf, 3),
                    "bbox": [x1, y1, x2, y2],
                })

        cv2.rectangle(frame, (0, 0), (320, 22), (10, 20, 38), -1)
        hud = f"{boat_id.upper()} YOLOv8 | PL:{counts['plastic']} RK:{counts['rock']} FS:{counts['fish']}"
        cv2.putText(frame, hud, (6, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (56, 189, 248), 1, cv2.LINE_AA)

        img_msg = Image()
        img_msg.header.stamp = self.get_clock().now().to_msg()
        img_msg.header.frame_id = f"{boat_id}_bow_cam"
        img_msg.height, img_msg.width = frame.shape[:2]
        img_msg.encoding = "bgr8"
        img_msg.is_bigendian = 0
        img_msg.step = frame.shape[1] * 3
        img_msg.data = frame.tobytes()
        self.img_pubs[boat_id].publish(img_msg)

        det_msg = String()
        det_msg.data = json.dumps({"boat": boat_id, "counts": counts, "detections": dets, "ts": round(time.time(), 2)})
        self.det_pubs[boat_id].publish(det_msg)

        self.vision_summary[boat_id] = counts
        smsg = String()
        smsg.data = json.dumps(self.vision_summary)
        self.summary_pub.publish(smsg)


def main(args=None):
    rclpy.init(args=args)
    node = DebrisVisionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
