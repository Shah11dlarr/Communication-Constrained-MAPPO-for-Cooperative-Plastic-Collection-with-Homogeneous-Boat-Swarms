import json
import os
import re
import time
import urllib.request

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


SYSTEM_PROMPT = """You are Master USV Agent (wamv0) of IUB Robotics autonomous marine debris collection swarm (wamv0, wamv1, wamv2).
Convert the human's English or Roman-Urdu command into strict JSON with keys:
- intent: one of ["status", "hold", "resume", "return_dock", "assign_zone", "set_network", "respawn_debris"]
- target_boat: one of ["all", "wamv0", "wamv1", "wamv2"]
- zone: one of [null, "north", "south", "east", "west"]
- delay_min_ms: number or null
- delay_max_ms: number or null
- packet_loss_rate: float (0.0 to 0.9) or null
- reply: short helpful confirmation reply in the same language as the user.
Return ONLY valid JSON."""


class SwarmMasterNode(Node):
    def __init__(self):
        super().__init__("swarm_master_node")
        self.declare_parameter("master_name", "wamv0")
        self.declare_parameter("agents", ["wamv0", "wamv1", "wamv2"])

        self.master_name = str(self.get_parameter("master_name").value)
        self.agents = list(self.get_parameter("agents").value)
        self.latest_telemetry = {}
        self.latest_world = {}
        self.latest_net = {}

        self.create_subscription(String, "/dashboard/chatbot_cmd", self._on_chatbot_cmd, 10)
        self.create_subscription(String, "/swarm/telemetry", self._on_telemetry, 10)
        self.create_subscription(String, "/swarm/world_state", self._on_world, 10)
        self.create_subscription(String, "/swarm/network_stats", self._on_net, 10)
        self.create_subscription(String, "/swarm/filtered_comm", self._on_filtered_comm, 50)

        self.raw_comm_pub = self.create_publisher(String, "/swarm/raw_comm", 50)
        self.task_pub = self.create_publisher(String, "/swarm/task_cmd", 10)
        self.net_cfg_pub = self.create_publisher(String, "/swarm/network_config", 10)
        self.world_cmd_pub = self.create_publisher(String, "/swarm/world_cmd", 10)
        self.reply_pub = self.create_publisher(String, "/dashboard/chatbot_reply", 10)
        self.status_pub = self.create_publisher(String, "/swarm/master_status", 10)

        self.get_logger().info(
            f"swarm_master_node ready ({self.master_name}) — LLM + Bilingual Command Engine active"
        )

    def _on_telemetry(self, msg: String):
        try:
            self.latest_telemetry = json.loads(msg.data)
        except Exception:
            pass

    def _on_world(self, msg: String):
        try:
            self.latest_world = json.loads(msg.data)
        except Exception:
            pass

    def _on_net(self, msg: String):
        try:
            self.latest_net = json.loads(msg.data)
        except Exception:
            pass

    def _on_filtered_comm(self, msg: String):
        try:
            pkt = json.loads(msg.data)
            mtype = pkt.get("type", "")
            if mtype in ("CLAIM", "HANDOFF_REQ", "HANDOFF_ACK", "UNLOAD_DONE"):
                st = String()
                st.data = json.dumps(
                    {
                        "master": self.master_name,
                        "observed_event": mtype,
                        "sender": pkt.get("sender"),
                        "detail": pkt,
                        "ts": round(time.time(), 2),
                    }
                )
                self.status_pub.publish(st)
        except Exception:
            pass

    def _try_llm_parse(self, text: str):
        """Optional real LLM call if Ollama or OpenAI-compatible API is configured."""
        api_key = os.environ.get("OPENAI_API_KEY", "").strip()
        ollama_url = os.environ.get("OLLAMA_URL", "http://127.0.0.1:11434/api/chat").strip()
        ollama_model = os.environ.get("OLLAMA_MODEL", "").strip()

        try:
            if api_key:
                url = os.environ.get("OPENAI_BASE_URL", "https://api.openai.com/v1/chat/completions")
                model = os.environ.get("OPENAI_MODEL", "gpt-4o-mini")
                body = json.dumps(
                    {
                        "model": model,
                        "temperature": 0.1,
                        "response_format": {"type": "json_object"},
                        "messages": [
                            {"role": "system", "content": SYSTEM_PROMPT},
                            {"role": "user", "content": text},
                        ],
                    }
                ).encode("utf-8")
                req = urllib.request.Request(
                    url,
                    data=body,
                    headers={"Content-Type": "application/json", "Authorization": f"Bearer {api_key}"},
                )
                with urllib.request.urlopen(req, timeout=4.0) as resp:
                    res = json.loads(resp.read().decode("utf-8"))
                    return json.loads(res["choices"][0]["message"]["content"]), f"LLM({model})"

            if ollama_model:
                body = json.dumps(
                    {
                        "model": ollama_model,
                        "stream": False,
                        "format": "json",
                        "messages": [
                            {"role": "system", "content": SYSTEM_PROMPT},
                            {"role": "user", "content": text},
                        ],
                    }
                ).encode("utf-8")
                req = urllib.request.Request(
                    ollama_url, data=body, headers={"Content-Type": "application/json"}
                )
                with urllib.request.urlopen(req, timeout=4.0) as resp:
                    res = json.loads(resp.read().decode("utf-8"))
                    return json.loads(res["message"]["content"]), f"Ollama({ollama_model})"
        except Exception:
            return None, None
        return None, None

    def _rule_parse(self, text: str):
        t = text.lower().strip()
        target = "all"
        if any(k in t for k in ("wamv0", "boat 0", "master")):
            target = "wamv0"
        elif any(k in t for k in ("wamv1", "agent 1", "boat 1", "pehli")):
            target = "wamv1"
        elif any(k in t for k in ("wamv2", "agent 2", "boat 2", "doosri", "dosri")):
            target = "wamv2"

        # 1. Respawn plastic debris
        if any(k in t for k in ("respawn", "spawn", "naya kachra", "new debris", "new plastic", "fresh")):
            return {"intent": "respawn_debris", "target_boat": "all"}, "Master-NLP"

        # 2. Network delay / packet loss update
        if any(k in t for k in ("delay", "loss", "packet", "network", "latency")):
            d_match = re.search(r"(\d+)\s*ms", t)
            l_match = re.search(r"(\d+(?:\.\d+)?)\s*%", t)
            delay_max = float(d_match.group(1)) if d_match else None
            loss_rate = (float(l_match.group(1)) / 100.0) if l_match else None
            if delay_max is not None or loss_rate is not None:
                return {
                    "intent": "set_network",
                    "target_boat": "all",
                    "delay_min_ms": max(50.0, delay_max * 0.25) if delay_max is not None else None,
                    "delay_max_ms": delay_max,
                    "packet_loss_rate": loss_rate,
                }, "Master-NLP"

        # 3. Status / report / battery / capacity query
        if any(
            k in t
            for k in (
                "status", "report", "batao", "kitna", "battery", "health", "capacity",
                "kahan", "where", "location", "khachra", "kachra", "how many", "summary",
            )
        ):
            return {"intent": "status", "target_boat": target}, "Master-NLP"

        # 4. Hold / Stop
        if any(k in t for k in ("stop", "hold", "pause", "ruko", "ruk", "band")):
            return {"intent": "hold", "target_boat": target}, "Master-NLP"

        # 5. Return to dock / Unload
        if any(k in t for k in ("return", "home", "dock", "wapas", "unload", "charge", "recharge")):
            return {"intent": "return_dock", "target_boat": target}, "Master-NLP"

        # 6. Assign Zone
        zone_map = {
            "north": ("north", "shimal", "upar"),
            "south": ("south", "junoob", "neeche"),
            "east": ("east", "mashriq", "dayen", "right"),
            "west": ("west", "maghrib", "bayen", "left"),
        }
        for z, keys in zone_map.items():
            if any(k in t for k in keys):
                return {"intent": "assign_zone", "target_boat": target, "zone": z}, "Master-NLP"

        # 7. Resume / Search / Collect
        return {"intent": "resume", "target_boat": target}, "Master-NLP"

    def _build_status_summary(self, target: str) -> str:
        boats = self.latest_telemetry.get("boats", {})
        w = self.latest_world
        net = self.latest_net
        lines = []
        if w:
            lines.append(
                f"Mission Wave {w.get('wave', 1)}: {w.get('collected_count', 0)}/{w.get('total_items', 0)} "
                f"plastic items collected ({w.get('collected_kg', 0.0)} kg)."
            )
        keys = [target] if target in boats else sorted(boats.keys())
        for b in keys:
            info = boats.get(b, {})
            pos = info.get("pos", [0, 0])
            lines.append(
                f"{b} [{info.get('state')}]: pos=({pos[0]}, {pos[1]}), "
                f"cap={info.get('load_items', 0)}/{info.get('max_cap_items', 4)}, "
                f"collected={info.get('total_collected_items', 0)} ({info.get('total_collected_kg', 0)}kg), "
                f"bat={info.get('battery_pct', 0)}%, health={info.get('health', 'OK')}"
            )
        if net:
            lines.append(
                f"Network: avg delay {net.get('avg_delay_ms', 0)}ms, loss {net.get('effective_loss_pct', 0)}%."
            )
        return " | ".join(lines) if lines else "Telemetry abhi load ho rahi hai..."

    def _send_reply(self, reply_text: str, engine: str, intent: str, target: str):
        msg = String()
        msg.data = json.dumps(
            {
                "sender": self.master_name,
                "engine": engine,
                "intent": intent,
                "target": target,
                "reply": reply_text,
                "ts": round(time.time(), 2),
            }
        )
        self.reply_pub.publish(msg)

    def _on_chatbot_cmd(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception:
            data = {"raw_text": msg.data, "source": "text"}

        raw_text = (data.get("raw_text") or "").strip()
        if not raw_text:
            return

        parsed, engine = self._try_llm_parse(raw_text)
        if not parsed:
            parsed, engine = self._rule_parse(raw_text)

        intent = parsed.get("intent", "resume")
        target = parsed.get("target_boat") or "all"
        zone = parsed.get("zone")

        if intent == "status":
            reply = self._build_status_summary(target)
            self._send_reply(reply, engine, intent, target)
            return

        if intent == "respawn_debris":
            wmsg = String()
            wmsg.data = json.dumps({"action": "respawn"})
            self.world_cmd_pub.publish(wmsg)
            self._send_reply(
                "Nayi floating plastic wave (27 items, 6 clusters) spawn kar di hai! Teeno boats search par hain.",
                engine, intent, "all"
            )
            return

        if intent == "set_network":
            cfg = {}
            if parsed.get("delay_min_ms") is not None:
                cfg["delay_min_ms"] = parsed["delay_min_ms"]
            if parsed.get("delay_max_ms") is not None:
                cfg["delay_max_ms"] = parsed["delay_max_ms"]
            if parsed.get("packet_loss_rate") is not None:
                cfg["packet_loss_rate"] = parsed["packet_loss_rate"]
            if cfg:
                nmsg = String()
                nmsg.data = json.dumps(cfg)
                self.net_cfg_pub.publish(nmsg)
            self._send_reply(
                f"Network filter updated: {cfg}", engine, intent, "all"
            )
            return

        # Dispatch MASTER_CMD through the constrained Network Filter (/swarm/raw_comm)
        pkt = {
            "type": "MASTER_CMD",
            "sender": self.master_name,
            "target_boat": target,
            "action": intent,
            "zone": zone,
            "raw_text": raw_text,
            "ts": round(time.time(), 2),
        }
        out_comm = String()
        out_comm.data = json.dumps(pkt)
        self.raw_comm_pub.publish(out_comm)
        self.task_pub.publish(out_comm)

        reply = parsed.get("reply") or (
            f"Master {self.master_name} dispatched '{intent}'"
            + (f" ({zone} sector)" if zone else "")
            + f" to {target} via constrained ROS 2 network."
        )
        self._send_reply(reply, engine, intent, target)
        self.get_logger().info(f"[{engine}] '{raw_text}' -> intent={intent} target={target} zone={zone}")


def main(args=None):
    rclpy.init(args=args)
    node = SwarmMasterNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
