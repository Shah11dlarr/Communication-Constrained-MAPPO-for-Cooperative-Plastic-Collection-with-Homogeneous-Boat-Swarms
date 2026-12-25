import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

import cv2
import numpy as np
import rclpy
from lotusim_msgs.msg import VesselPositionArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String


DASHBOARD_HTML = r"""<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>IUB ROBOTICS — USV Swarm Command & MAPPO Dashboard</title>
  <style>
    * { box-sizing: border-box; }
    body { font-family: 'Segoe UI', Arial, sans-serif; background: #070d19; color: #e2e8f0; margin: 0; padding: 14px; }
    .header { display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center; gap: 10px;
              background: linear-gradient(90deg, #0c1f3a, #102a4c); border: 1px solid #1e3a5f; border-radius: 10px;
              padding: 12px 16px; margin-bottom: 14px; }
    .brand { font-size: 20px; font-weight: 800; letter-spacing: 1px; color: #38bdf8; }
    .sub { font-size: 12px; color: #94a3b8; }
    .pills { display: flex; flex-wrap: wrap; gap: 8px; align-items: center; }
    .pill { background: #0f172a; border: 1px solid #334155; border-radius: 999px; padding: 5px 12px; font-size: 12px; }
    .pill b { color: #38bdf8; }
    button { padding: 7px 12px; border-radius: 7px; border: none; background: #0284c7; color: #fff; font-weight: 600;
             cursor: pointer; font-size: 12px; }
    button:hover { opacity: 0.9; }
    button.green { background: #059669; }
    button.amber { background: #d97706; }
    button.red { background: #dc2626; }
    button.purple { background: #7c3aed; }

    .main-grid { display: grid; grid-template-columns: 1.55fr 1fr; gap: 14px; margin-bottom: 14px; }
    @media (max-width: 1100px) { .main-grid { grid-template-columns: 1fr; } }
    .box { background: #0f172a; border: 1px solid #1e293b; border-radius: 10px; padding: 12px; }
    .box-title { font-weight: 700; font-size: 14px; color: #f8fafc; margin-bottom: 8px;
                 display: flex; justify-content: space-between; align-items: center; }

    #mapCanvas { width: 100%; height: 430px; background: #031527; border: 1px solid #1e3a5f; border-radius: 8px; display: block; }
    .legend { display: flex; flex-wrap: wrap; gap: 12px; font-size: 11px; color: #cbd5e1; margin-top: 8px; }
    .dot { display: inline-block; width: 10px; height: 10px; border-radius: 50%; margin-right: 4px; vertical-align: middle; }

    .boats-grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 12px; margin-bottom: 14px; }
    @media (max-width: 950px) { .boats-grid { grid-template-columns: 1fr; } }
    .boat-card { background: #0f172a; border: 1px solid #1e293b; border-radius: 10px; padding: 12px; }
    .boat-head { display: flex; justify-content: space-between; align-items: center; margin-bottom: 8px; }
    .badge { padding: 3px 8px; border-radius: 6px; font-size: 11px; font-weight: 700; }
    .st-SEARCH { background: #0369a1; color: #e0f2fe; }
    .st-APPROACH_DEBRIS { background: #059669; color: #ecfdf5; }
    .st-ASSIST_HANDOFF { background: #7c3aed; color: #f5f3ff; }
    .st-RETURN_DOCK { background: #d97706; color: #fffbeb; }
    .st-HOLD { background: #dc2626; color: #fef2f2; }
    .health-OK { color: #34d399; font-weight: 700; }
    .health-WARN { color: #fbbf24; font-weight: 700; }
    .health-CRIT { color: #f87171; font-weight: 700; }

    .bar-wrap { margin: 6px 0; font-size: 12px; }
    .bar-bg { background: #1e293b; border-radius: 6px; height: 8px; overflow: hidden; margin-top: 3px; }
    .bar-fill { height: 100%; transition: width 0.3s; }
    .meta-kv { font-size: 12px; color: #94a3b8; line-height: 1.55; margin-top: 6px; }
    .meta-kv b { color: #e2e8f0; }

    .chat-log { background: #020617; border: 1px solid #1e293b; border-radius: 8px; height: 220px;
                overflow-y: auto; padding: 8px; margin-bottom: 8px; font-size: 12px; }
    .msg-user { background: #1e3a8a; color: #eff6ff; padding: 6px 9px; border-radius: 8px; margin: 4px 0 4px 28px; }
    .msg-bot { background: #14532d; color: #ecfdf5; padding: 6px 9px; border-radius: 8px; margin: 4px 28px 4px 0; }
    .chat-row { display: flex; gap: 6px; }
    input[type="text"] { flex: 1; padding: 8px 10px; border-radius: 7px; border: 1px solid #334155;
                         background: #020617; color: #fff; font-size: 13px; }
    .chips { display: flex; flex-wrap: wrap; gap: 5px; margin-top: 8px; }
    .chip { background: #1e293b; color: #cbd5e1; border: 1px solid #334155; padding: 4px 8px;
            border-radius: 999px; font-size: 11px; cursor: pointer; }
    .chip:hover { background: #334155; }

    .net-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; font-size: 12px; margin-top: 8px; }
    .slider-row { margin-bottom: 6px; }
    .slider-row input { width: 100%; }
    .log-box { background: #020617; border: 1px solid #1e293b; border-radius: 8px; height: 155px;
               overflow-y: auto; padding: 8px; font-family: Consolas, monospace; font-size: 11px; color: #cbd5e1; }
  </style>
</head>
<body>
  <div class="header">
    <div>
      <div class="brand">IUB ROBOTICS — USV SWARM COMMAND</div>
      <div class="sub">Communication-Constrained MAPPO · A* + APF · Real-Time Dead Reckoning · Claim & Capacity Handoff</div>
    </div>
    <div class="pills">
      <div class="pill">Wave: <b id="waveNum">1</b></div>
      <div class="pill">Plastic Collected: <b id="missionCount">0/0</b> (<b id="missionKg">0.00 kg</b>)</div>
      <div class="pill">Avg Delay: <b id="hdrDelay">0 ms</b> | Loss: <b id="hdrLoss">0%</b></div>
      <button class="purple" onclick="respawnDebris()">+ Respawn Plastic</button>
      <button class="green" onclick="sendCmd('resume all boats', 'button')">Resume</button>
      <button class="red" onclick="sendCmd('hold all boats', 'button')">Hold</button>
      <button class="amber" onclick="sendCmd('return all boats to dock', 'button')">Recall Dock</button>
    </div>
  </div>

  <div class="main-grid">
    <div class="box">
      <div class="box-title">
        <span>Live 2D Tactical Water Map (True Pose + Dead-Reckoning Belief)</span>
        <span id="nsBadge" style="font-size:11px;color:#38bdf8;">Waiting for sim...</span>
      </div>
      <canvas id="mapCanvas" width="840" height="430"></canvas>
      <div class="legend">
        <span><i class="dot" style="background:#facc15"></i>wamv0 (Master)</span>
        <span><i class="dot" style="background:#38bdf8"></i>wamv1 (Agent 1)</span>
        <span><i class="dot" style="background:#34d399"></i>wamv2 (Agent 2)</span>
        <span><i class="dot" style="background:#f97316"></i>Plastic Bottle/Bag/Wrapper</span>
        <span><i class="dot" style="background:#ef4444"></i>Rock Obstacle</span>
        <span><i class="dot" style="background:#a855f7"></i>Fish Zone (Protect)</span>
        <span><i class="dot" style="background:#94a3b8"></i>Dock / Unload</span>
      </div>
    </div>

    <div class="box" style="display:flex;flex-direction:column;justify-content:space-between;">
      <div>
        <div class="box-title">
          <span>Master Agent LLM Chatbot (Text & Voice → wamv0)</span>
          <label style="font-size:11px;color:#94a3b8;cursor:pointer;">
            <input id="ttsToggle" type="checkbox" checked /> Voice Reply
          </label>
        </div>
        <div id="chatLog" class="chat-log"></div>
        <div class="chat-row">
          <input id="cmdInput" type="text" placeholder="Type or speak (English / Roman-Urdu)..."
                 onkeydown="if(event.key==='Enter') sendTextCmd();" />
          <button onclick="sendTextCmd()">Send</button>
          <button class="green" onclick="startVoiceCmd()">🎤 Voice</button>
        </div>
        <div class="chips">
          <span class="chip" onclick="sendCmd('status batao', 'chip')">Status batao</span>
          <span class="chip" onclick="sendCmd('wamv1 ko north bhejo', 'chip')">wamv1 → North</span>
          <span class="chip" onclick="sendCmd('wamv2 ko east bhejo', 'chip')">wamv2 → East</span>
          <span class="chip" onclick="sendCmd('naya kachra spawn karo', 'chip')">Spawn Debris</span>
          <span class="chip" onclick="sendCmd('delay 800ms loss 25%', 'chip')">Weak Net (800ms/25%)</span>
          <span class="chip" onclick="sendCmd('sab wapas dock par aao', 'chip')">Recall All</span>
        </div>
      </div>

      <div style="margin-top:12px;border-top:1px solid #1e293b;padding-top:10px;">
        <div class="box-title">
          <span>Constrained ROS 2 Network Filter (Live Fault Injection)</span>
          <span id="netPackets" style="font-size:11px;color:#94a3b8;">RX: 0 | Drop: 0</span>
        </div>
        <div class="net-grid">
          <div class="slider-row">
            Max Delay: <b id="lblDelay">600 ms</b>
            <input id="slDelay" type="range" min="0" max="1500" step="50" value="600"
                   oninput="document.getElementById('lblDelay').textContent=this.value+' ms'"
                   onchange="pushNetConfig()" />
          </div>
          <div class="slider-row">
            Packet Loss: <b id="lblLoss">15%</b>
            <input id="slLoss" type="range" min="0" max="60" step="5" value="15"
                   oninput="document.getElementById('lblLoss').textContent=this.value+'%'"
                   onchange="pushNetConfig()" />
          </div>
        </div>
      </div>
    </div>
  </div>

  <div class="boats-grid" id="boatsGrid"></div>

  <div class="box" style="margin-bottom:14px;">
    <div class="box-title">
      <span>Live Onboard YOLOv8 Marine Vision Feeds (Plastic=COLLECT · Rock=AVOID · Fish=PROTECT)</span>
      <span id="policyBadge" style="font-size:11px;color:#34d399;font-weight:700;">Policy: Loading...</span>
    </div>
    <div style="display:grid;grid-template-columns:repeat(3,1fr);gap:10px;">
      <div style="text-align:center;">
        <div style="font-size:11px;color:#facc15;font-weight:700;margin-bottom:4px;">WAMV0 (Master) Bow Camera</div>
        <img id="cam_wamv0" src="/snap/wamv0" style="width:100%;border-radius:8px;border:1px solid #334155;background:#020617;min-height:165px;" />
      </div>
      <div style="text-align:center;">
        <div style="font-size:11px;color:#38bdf8;font-weight:700;margin-bottom:4px;">WAMV1 (Agent 1) Bow Camera</div>
        <img id="cam_wamv1" src="/snap/wamv1" style="width:100%;border-radius:8px;border:1px solid #334155;background:#020617;min-height:165px;" />
      </div>
      <div style="text-align:center;">
        <div style="font-size:11px;color:#34d399;font-weight:700;margin-bottom:4px;">WAMV2 (Agent 2) Bow Camera</div>
        <img id="cam_wamv2" src="/snap/wamv2" style="width:100%;border-radius:8px;border:1px solid #334155;background:#020617;min-height:165px;" />
      </div>
    </div>
  </div>

  <div class="box">
    <div class="box-title">
      <span>Live Inter-Boat Communication & Protocol Log (CLAIM / PICKUP / HANDOFF / UNLOAD)</span>
      <span style="font-size:11px;color:#94a3b8;">Filtered through /swarm/raw_comm → /swarm/filtered_comm</span>
    </div>
    <div id="commLog" class="log-box"></div>
  </div>

  <script>
    setInterval(() => {
      const ts = Date.now();
      ['wamv0', 'wamv1', 'wamv2'].forEach(b => {
        const img = document.getElementById('cam_' + b);
        if (img) img.src = `/snap/${b}?t=${ts}`;
      });
    }, 600);
    const BOAT_COLORS = { wamv0: '#facc15', wamv1: '#38bdf8', wamv2: '#34d399' };
    const trails = { wamv0: [], wamv1: [], wamv2: [] };
    let lastReplyCount = 0;

    function speakText(txt) {
      if (!document.getElementById('ttsToggle').checked || !window.speechSynthesis) return;
      try {
        window.speechSynthesis.cancel();
        const u = new SpeechSynthesisUtterance(txt.slice(0, 220));
        u.rate = 1.05;
        window.speechSynthesis.speak(u);
      } catch (e) {}
    }

    function drawMap(data) {
      const canvas = document.getElementById('mapCanvas');
      const ctx = canvas.getContext('2d');
      const W = canvas.width, H = canvas.height;
      ctx.clearRect(0, 0, W, H);

      const world = data.world || {};
      const boats = (data.telemetry && data.telemetry.boats) || {};
      const center = world.center || [-2010, -1600];
      const cx = center[0], cy = center[1];
      const scale = 3.8; // px per meter

      const toPx = (x, y) => [W / 2 + (x - cx) * scale, H / 2 - (y - cy) * scale];

      // Grid lines every 20m
      ctx.strokeStyle = '#0c2744';
      ctx.lineWidth = 1;
      for (let m = -100; m <= 100; m += 20) {
        const [gx, gy] = toPx(cx + m, cy + m);
        ctx.beginPath(); ctx.moveTo(gx, 0); ctx.lineTo(gx, H); ctx.stroke();
        ctx.beginPath(); ctx.moveTo(0, gy); ctx.lineTo(W, gy); ctx.stroke();
      }

      // Rocks (avoid)
      for (const r of (world.rocks || [])) {
        const [px, py] = toPx(r.x, r.y);
        ctx.fillStyle = 'rgba(239,68,68,0.28)';
        ctx.strokeStyle = '#ef4444';
        ctx.lineWidth = 2;
        ctx.beginPath(); ctx.arc(px, py, (r.radius || 4) * scale, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
        ctx.fillStyle = '#fca5a5'; ctx.font = '10px Segoe UI'; ctx.fillText('ROCK', px - 13, py + 3);
      }

      // Fish zones (protect)
      for (const f of (world.fish || [])) {
        const [px, py] = toPx(f.x, f.y);
        ctx.fillStyle = 'rgba(168,85,247,0.20)';
        ctx.strokeStyle = '#a855f7';
        ctx.lineWidth = 1.5;
        ctx.beginPath(); ctx.arc(px, py, (f.radius || 3.5) * scale, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
        ctx.fillStyle = '#d8b4fe'; ctx.font = '10px Segoe UI'; ctx.fillText('FISH', px - 11, py + 3);
      }

      // Cluster labels & remaining plastic items
      for (const cl of (world.clusters || [])) {
        const [px, py] = toPx(cl.x, cl.y);
        ctx.strokeStyle = 'rgba(249,115,22,0.45)';
        ctx.setLineDash([4, 4]);
        ctx.beginPath(); ctx.arc(px, py, 20, 0, Math.PI * 2); ctx.stroke();
        ctx.setLineDash([]);
        ctx.fillStyle = '#fdba74'; ctx.font = 'bold 11px Segoe UI';
        ctx.fillText(`${cl.cluster_id} (${cl.remaining_count})`, px - 16, py - 24);
      }
      for (const it of (world.remaining_items || [])) {
        const [px, py] = toPx(it.x, it.y);
        ctx.fillStyle = it.type === 'plastic_bottle' ? '#fb923c' : (it.type === 'plastic_bag' ? '#fde047' : '#f472b6');
        ctx.beginPath(); ctx.arc(px, py, 4, 0, Math.PI * 2); ctx.fill();
      }

      // Boats, docks, trails, target lines, dead-reckoning ghosts
      for (const bid of ['wamv0', 'wamv1', 'wamv2']) {
        const b = boats[bid];
        if (!b || !b.pos) continue;
        const col = BOAT_COLORS[bid];
        const [bx, by] = toPx(b.pos[0], b.pos[1]);

        // Dock marker
        if (b.dock_xy) {
          const [dx, dy] = toPx(b.dock_xy[0], b.dock_xy[1]);
          ctx.strokeStyle = '#64748b'; ctx.strokeRect(dx - 5, dy - 5, 10, 10);
        }

        // Trail
        const tr = trails[bid];
        if (tr.length === 0 || Math.hypot(tr[tr.length - 1][0] - b.pos[0], tr[tr.length - 1][1] - b.pos[1]) > 0.8) {
          tr.push([b.pos[0], b.pos[1]]);
          if (tr.length > 75) tr.shift();
        }
        if (tr.length > 1) {
          ctx.strokeStyle = col + '66'; ctx.lineWidth = 2;
          ctx.beginPath();
          tr.forEach((p, i) => {
            const [tx, ty] = toPx(p[0], p[1]);
            if (i === 0) ctx.moveTo(tx, ty); else ctx.lineTo(tx, ty);
          });
          ctx.stroke();
        }

        // Active goal / handoff line
        if (b.target_xy) {
          const [gx, gy] = toPx(b.target_xy[0], b.target_xy[1]);
          ctx.strokeStyle = b.state === 'ASSIST_HANDOFF' ? '#c084fc' : col;
          ctx.lineWidth = b.state === 'ASSIST_HANDOFF' ? 2 : 1.2;
          ctx.setLineDash([5, 4]);
          ctx.beginPath(); ctx.moveTo(bx, by); ctx.lineTo(gx, gy); ctx.stroke();
          ctx.setLineDash([]);
        }

        // Boat triangle oriented by yaw
        const rad = -(b.yaw_deg || 0) * Math.PI / 180;
        ctx.save();
        ctx.translate(bx, by);
        ctx.rotate(rad);
        ctx.fillStyle = col;
        ctx.beginPath();
        ctx.moveTo(11, 0); ctx.lineTo(-8, -6); ctx.lineTo(-5, 0); ctx.lineTo(-8, 6); ctx.closePath();
        ctx.fill();
        ctx.restore();

        ctx.fillStyle = '#f8fafc'; ctx.font = 'bold 11px Segoe UI';
        ctx.fillText(`${bid} [${b.load_items}/${b.max_cap_items}]`, bx + 12, by - 6);
      }
    }

    function renderBoatCards(data) {
      const boats = (data.telemetry && data.telemetry.boats) || {};
      const grid = document.getElementById('boatsGrid');
      let html = '';
      for (const bid of ['wamv0', 'wamv1', 'wamv2']) {
        const b = boats[bid] || {};
        const pos = b.pos || [0, 0];
        const capPct = Math.min(100, Math.round(((b.load_items || 0) / Math.max(1, b.max_cap_items || 4)) * 100));
        const batPct = Math.round(b.battery_pct || 0);
        const h = b.health || 'OK';
        const hCls = h === 'OK' ? 'health-OK' : (h === 'LOW_BATTERY' ? 'health-CRIT' : 'health-WARN');
        const peers = b.neighbor_tracking || {};
        const peerTxt = Object.entries(peers)
          .map(([k, v]) => `${k}: err ${v.err_m}m (${Math.round(v.age_ms)}ms)`)
          .join(' · ') || 'waiting...';

        html += `
          <div class="boat-card" style="border-top:3px solid ${BOAT_COLORS[bid]};">
            <div class="boat-head">
              <div><b style="color:${BOAT_COLORS[bid]};font-size:15px;">${bid.toUpperCase()}</b>
                   <span style="font-size:11px;color:#94a3b8;">(${b.role || 'AGENT'})</span></div>
              <span class="badge st-${b.state || 'SEARCH'}">${b.state || 'SEARCH'}</span>
            </div>
            <div class="bar-wrap">
              Capacity: <b>${b.load_items || 0} / ${b.max_cap_items || 4} items</b> (${(b.load_kg || 0).toFixed(2)} kg)
              <div class="bar-bg"><div class="bar-fill" style="width:${capPct}%;background:${capPct>=100?'#ef4444':'#38bdf8'};"></div></div>
            </div>
            <div class="bar-wrap">
              Battery: <b>${batPct}%</b> &nbsp;|&nbsp; Health: <span class="${hCls}">${h}</span>
              <div class="bar-bg"><div class="bar-fill" style="width:${batPct}%;background:${batPct<=25?'#ef4444':'#22c55e'};"></div></div>
            </div>
            <div class="meta-kv">
              Pos: <b>(${pos[0]}, ${pos[1]})</b> · Spd: <b>${b.speed_mps || 0} m/s</b> · Yaw: <b>${b.yaw_deg || 0}°</b><br/>
              Total Collected: <b>${b.total_collected_items || 0} items (${(b.total_collected_kg || 0).toFixed(2)} kg)</b><br/>
              Active Claim: <b>${b.claimed_cluster || 'None'}</b> · Handoff: <b>${b.handoff_cluster || 'None'}</b><br/>
              Peer Tracking: <b>${peerTxt}</b>
            </div>
          </div>`;
      }
      grid.innerHTML = html;
    }

    function renderChat(data) {
      const chat = data.chat_history || [];
      const box = document.getElementById('chatLog');
      box.innerHTML = chat.map(item => {
        if (item.who === 'human') {
          return `<div class="msg-user"><b>You [${item.source}]:</b> ${item.text}</div>`;
        }
        return `<div class="msg-bot"><b>Master wamv0 [${item.engine || 'NLP'}]:</b> ${item.text}</div>`;
      }).join('');
      box.scrollTop = box.scrollHeight;

      const botReplies = chat.filter(c => c.who === 'master');
      if (botReplies.length > lastReplyCount) {
        lastReplyCount = botReplies.length;
        speakText(botReplies[botReplies.length - 1].text);
      }
    }

    async function refreshState() {
      try {
        const res = await fetch('/api/state');
        const data = await res.json();
        const w = data.world || {};
        const net = data.network || {};
        const tel = data.telemetry || {};

        document.getElementById('waveNum').textContent = w.wave || 1;
        document.getElementById('missionCount').textContent = `${w.collected_count || 0}/${w.total_items || 0}`;
        document.getElementById('missionKg').textContent = `${(w.collected_kg || 0).toFixed(2)} kg`;
        document.getElementById('hdrDelay').textContent = `${net.avg_delay_ms || 0} ms`;
        document.getElementById('hdrLoss').textContent = `${net.effective_loss_pct || 0}%`;
        document.getElementById('nsBadge').textContent = tel.active_ns ? `Connected: ${tel.active_ns}` : 'Waiting for sim...';
        const pEl = document.getElementById('policyBadge');
        if (pEl) pEl.textContent = `Policy: ${tel.policy_mode || 'Heuristic + A*/APF'}`;
        document.getElementById('netPackets').textContent =
          `RX: ${net.total_rx || 0} | Delivered: ${net.total_delivered || 0} | Dropped: ${net.total_dropped || 0}`;

        drawMap(data);
        renderBoatCards(data);
        renderChat(data);

        const logs = (tel.comm_events || []).map(e => `[${e.ts}] ${e.msg}`).reverse();
        const pickups = (data.pickups || []).map(p => `[${p.ts}] [PICKUP] ${p.boat} -> ${p.item_id} (${p.type}, ${p.cluster_id}) dist=${p.dist_m}m`).reverse();
        document.getElementById('commLog').textContent = [...logs, ...pickups].slice(0, 30).join('\n');
      } catch (e) {}
    }

    async function sendCmd(rawText, source) {
      if (!rawText || !rawText.trim()) return;
      await fetch('/api/command', {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({source: source, raw_text: rawText.trim()})
      });
      refreshState();
    }

    function sendTextCmd() {
      const inp = document.getElementById('cmdInput');
      sendCmd(inp.value, 'text');
      inp.value = '';
    }

    async function respawnDebris() {
      await sendCmd('respawn plastic debris', 'button');
    }

    async function pushNetConfig() {
      const dMax = parseFloat(document.getElementById('slDelay').value);
      const loss = parseFloat(document.getElementById('slLoss').value) / 100.0;
      await fetch('/api/network', {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({delay_min_ms: Math.round(dMax * 0.25), delay_max_ms: dMax, packet_loss_rate: loss})
      });
    }

    function startVoiceCmd() {
      const SpeechRec = window.SpeechRecognition || window.webkitSpeechRecognition;
      if (!SpeechRec) { alert('Browser SpeechRecognition not supported — use Chrome/Edge or type command.'); return; }
      const rec = new SpeechRec();
      rec.lang = 'en-US';
      rec.onresult = (ev) => sendCmd(ev.results[0][0].transcript, 'voice');
      rec.start();
    }

    setInterval(refreshState, 600);
    refreshState();
  </script>
</body>
</html>
"""


class SwarmDashboardBridge(Node):
    def __init__(self):
        super().__init__("swarm_dashboard_bridge")
        self.declare_parameter("port", 8080)
        port = int(self.get_parameter("port").value)

        self.lock = threading.Lock()
        self.telemetry = {}
        self.world = {}
        self.network = {}
        self.pickups = []
        self.chat_history = [
            {
                "who": "master",
                "engine": "Master-NLP",
                "text": "IUB Robotics Master Agent (wamv0) online. Voice ya text se command dein — e.g. 'status batao', 'wamv1 ko north bhejo', ya 'naya kachra spawn karo'.",
                "ts": round(time.time(), 1),
            }
        ]
        self.jpegs = {"wamv0": None, "wamv1": None, "wamv2": None}

        self.cmd_pub = self.create_publisher(String, "/dashboard/chatbot_cmd", 10)
        self.net_cfg_pub = self.create_publisher(String, "/swarm/network_config", 10)

        self.create_subscription(String, "/swarm/telemetry", self._on_telemetry, 10)
        self.create_subscription(String, "/swarm/world_state", self._on_world, 10)
        self.create_subscription(String, "/swarm/network_stats", self._on_network, 10)
        self.create_subscription(String, "/swarm/pickup_events", self._on_pickup, 20)
        self.create_subscription(String, "/dashboard/chatbot_reply", self._on_reply, 10)

        for b in ("wamv0", "wamv1", "wamv2"):
            self.create_subscription(Image, f"/{b}/viz_image", lambda m, boat=b: self._on_img(m, boat), 10)

        self._start_http_server(port)
        self.get_logger().info(f"IUB Robotics Dashboard live at http://localhost:{port}")

    def _on_telemetry(self, msg: String):
        try:
            with self.lock:
                self.telemetry = json.loads(msg.data)
        except Exception:
            pass

    def _on_world(self, msg: String):
        try:
            with self.lock:
                self.world = json.loads(msg.data)
        except Exception:
            pass

    def _on_network(self, msg: String):
        try:
            with self.lock:
                self.network = json.loads(msg.data)
        except Exception:
            pass

    def _on_pickup(self, msg: String):
        try:
            ev = json.loads(msg.data)
            with self.lock:
                self.pickups.append(ev)
                self.pickups = self.pickups[-40:]
        except Exception:
            pass

    def _on_reply(self, msg: String):
        try:
            rep = json.loads(msg.data)
            with self.lock:
                self.chat_history.append(
                    {
                        "who": "master",
                        "engine": rep.get("engine", "Master"),
                        "text": rep.get("reply", ""),
                        "ts": rep.get("ts", round(time.time(), 1)),
                    }
                )
                self.chat_history = self.chat_history[-40:]
        except Exception:
            pass

    def _on_img(self, msg: Image, boat: str):
        if msg.encoding not in ("bgr8", "rgb8") or msg.width <= 0 or msg.height <= 0:
            return
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
        bgr = arr[:, :, ::-1] if msg.encoding == "rgb8" else arr
        ok, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
        if ok:
            with self.lock:
                self.jpegs[boat] = buf.tobytes()

    def publish_chatbot_command(self, source: str, raw_text: str):
        m = String()
        m.data = json.dumps({"source": source, "raw_text": raw_text, "ts": round(time.time(), 1)})
        self.cmd_pub.publish(m)
        with self.lock:
            self.chat_history.append(
                {"who": "human", "source": source, "text": raw_text, "ts": round(time.time(), 1)}
            )
            self.chat_history = self.chat_history[-40:]

    def publish_network_config(self, cfg: dict):
        m = String()
        m.data = json.dumps(cfg)
        self.net_cfg_pub.publish(m)

    def _start_http_server(self, port: int):
        bridge = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format, *args):
                return

            def do_GET(self):
                path = urlparse(self.path).path
                if path == "/":
                    raw = DASHBOARD_HTML.encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(raw)))
                    self.end_headers()
                    self.wfile.write(raw)
                elif path == "/api/state":
                    with bridge.lock:
                        state = {
                            "telemetry": bridge.telemetry,
                            "world": bridge.world,
                            "network": bridge.network,
                            "pickups": bridge.pickups[-20:],
                            "chat_history": bridge.chat_history[-25:],
                        }
                    raw = json.dumps(state).encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Content-Length", str(len(raw)))
                    self.end_headers()
                    self.wfile.write(raw)
                elif path.startswith("/snap/"):
                    boat = path.split("/")[-1].split("?")[0]
                    if boat not in bridge.jpegs:
                        self.send_response(404)
                        self.end_headers()
                        return
                    with bridge.lock:
                        jpg = bridge.jpegs[boat]
                    if not jpg:
                        self.send_response(204)
                        self.end_headers()
                        return
                    self.send_response(200)
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("Content-Length", str(len(jpg)))
                    self.end_headers()
                    self.wfile.write(jpg)
                elif path.startswith("/mjpeg/"):
                    boat = path.split("/")[-1]
                    if boat not in bridge.jpegs:
                        self.send_response(404)
                        self.end_headers()
                        return
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.end_headers()
                    try:
                        while True:
                            with bridge.lock:
                                jpg = bridge.jpegs[boat]
                            if jpg:
                                self.wfile.write(
                                    b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n"
                                )
                            time.sleep(0.25)
                    except Exception:
                        pass
                else:
                    self.send_response(404)
                    self.end_headers()

            def do_POST(self):
                path = urlparse(self.path).path
                length = int(self.headers.get("Content-Length", "0"))
                body = self.rfile.read(length).decode("utf-8") if length > 0 else "{}"
                try:
                    payload = json.loads(body)
                except Exception:
                    payload = {}

                if path == "/api/command":
                    bridge.publish_chatbot_command(
                        payload.get("source", "text"),
                        payload.get("raw_text", ""),
                    )
                elif path == "/api/network":
                    bridge.publish_network_config(payload)
                else:
                    self.send_response(404)
                    self.end_headers()
                    return

                resp = b'{"status":"ok"}'
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(resp)))
                self.end_headers()
                self.wfile.write(resp)

        class _ReuseHTTP(ThreadingHTTPServer):
            allow_reuse_address = True
        srv = _ReuseHTTP(("0.0.0.0", port), Handler)
        threading.Thread(target=srv.serve_forever, daemon=True).start()


def main(args=None):
    rclpy.init(args=args)
    node = SwarmDashboardBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
