#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""多路关节角录制、回放、统计诊断与同一时间轴叠图可视化工具（不依赖 ROS2）。

支持四路必选流（`ik` 解算、`sim_current` 仿真当前、`sim_command` 仿真下发、
`real_measured` 真机实际）及可选第五路（`follow_command` 跟随限速下发）：

  # 1. 实时录制（经 Zenoh 或 --tcp 采集到 JSONL）
  python3 teleop/scripts/joint_telemetry_tool.py record --out /tmp/joints.jsonl

  # 2. 离线诊断摘要（帧率、缺帧跳号、过期/断连统计、各环节分段误差）
  python3 teleop/scripts/joint_telemetry_tool.py summary --in /tmp/joints.jsonl

  # 3. 按时序回放（重放到 Zenoh / 本地 TCP 端口，供订阅端调试）
  python3 teleop/scripts/joint_telemetry_tool.py replay --in /tmp/joints.jsonl --speed 1.0

  # 4. 同一时间轴四路叠图（导出离线自包含交互式 HTML，或可选 matplotlib PNG/窗口）
  python3 teleop/scripts/joint_telemetry_tool.py plot --in /tmp/joints.jsonl --html /tmp/joints.html
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
import os
import signal
import sys
import threading
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

_SRC = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src")
if _SRC not in sys.path and os.path.isdir(_SRC):
    sys.path.insert(0, _SRC)

from litearm_teleop.joint_stream import (  # noqa: E402
    ALL_STREAMS,
    DEFAULT_ARM_ID,
    DEFAULT_ZENOH_CONNECT,
    DEFAULT_ZENOH_MODE,
    JOINT_NAMES,
    PREFIX,
    STREAM_FOLLOW_COMMAND,
    STREAM_IK,
    STREAM_REAL_MEASURED,
    STREAM_SIM_COMMAND,
    STREAM_SIM_CURRENT,
    AsyncJointPublisher,
    JointStreamSubscriber,
    StreamTracker,
    TimelineAligner,
    mono_s_to_ns,
    validate_record,
)

MAX_RECORD_LINES = 500_000

STREAM_LABELS = {
    STREAM_IK: "解算关节角 (ik)",
    STREAM_SIM_CURRENT: "仿真当前角 (sim_current)",
    STREAM_SIM_COMMAND: "仿真下发角 (sim_command)",
    STREAM_FOLLOW_COMMAND: "跟随固件下发角 (follow_command)",
    STREAM_REAL_MEASURED: "真机实际角 (real_measured)",
}

STREAM_COLORS = {
    STREAM_IK: "#ff7f0e",
    STREAM_SIM_CURRENT: "#1f77b4",
    STREAM_SIM_COMMAND: "#2ca02c",
    STREAM_FOLLOW_COMMAND: "#9467bd",
    STREAM_REAL_MEASURED: "#d62728",
}


def load_jsonl(path: str) -> List[Dict[str, Any]]:
    records: List[Dict[str, Any]] = []
    with open(path, "r", encoding="utf-8") as f:
        for line in f:
            raw = line.strip()
            if not raw:
                continue
            try:
                rec = json.loads(raw)
            except ValueError:
                continue
            if validate_record(rec):
                records.append(rec)
    return records


def align_records(records: Sequence[Dict[str, Any]]) -> Tuple[TimelineAligner, List[Tuple[float, Dict[str, Any]]]]:
    aligner = TimelineAligner()
    aligner.prepare_batch(records)
    paired = [(aligner.align_s(rec), rec) for rec in records]
    paired.sort(key=lambda item: (item[0], item[1]["seq"]))
    return aligner, paired


def _nearest_valid_q(
    series: List[Tuple[float, List[float]]], t_s: float, max_dt: float = 0.03
) -> Optional[List[float]]:
    if not series:
        return None
    times = [item[0] for item in series]
    idx = bisect.bisect_left(times, t_s)
    candidates = []
    if idx < len(series):
        candidates.append(series[idx])
    if idx > 0:
        candidates.append(series[idx - 1])
    best = min(candidates, key=lambda item: abs(item[0] - t_s))
    return best[1] if abs(best[0] - t_s) <= max_dt else None


def format_summary(records: Sequence[Dict[str, Any]]) -> str:
    if not records:
        return "没有有效的关节流样本。"
    _, paired = align_records(records)
    tracker = StreamTracker()
    tracker.aligner = TimelineAligner()
    tracker.aligner.prepare_batch(records)

    valid_series: Dict[Tuple[str, str], List[Tuple[float, List[float]]]] = {}
    arms_seen: List[str] = []
    for t_s, rec in paired:
        tracker.add(rec)
        arm = str(rec["arm"])
        if arm not in arms_seen:
            arms_seen.append(arm)
        if rec["valid"] and rec.get("q") is not None:
            valid_series.setdefault((arm, rec["stream"]), []).append((t_s, list(rec["q"])))

    span_s = paired[-1][0] - paired[0][0] if len(paired) > 1 else 0.0
    lines = [
        f"=== 关节角流诊断摘要（总帧数={len(paired)}，时间跨度={span_s:.3f}s，臂={','.join(arms_seen)}）==="
    ]
    order = {name: idx for idx, name in enumerate(ALL_STREAMS)}
    for (arm, stream), st in sorted(
        tracker.stats.items(), key=lambda kv: (kv[0][0], order.get(kv[0][1], 99))
    ):
        hz = tracker.hz(arm, stream)
        states_desc = ", ".join(f"{k}:{v}" for k, v in sorted(st["states"].items()))
        lines.append(
            f"  [{arm}] {stream:14s} | 样本={st['count']:5d} (有效={st['valid_count']:5d}, "
            f"无效={st['invalid_count']:4d}) | {hz:6.1f} Hz | 缺帧跳号={st['missing_frames']:3d} "
            f"| 发端丢帧={st['publisher_dropped']:3d} | 状态=[{states_desc}]"
        )

    pairs = [
        ("解算 vs 仿真当前", STREAM_IK, STREAM_SIM_CURRENT),
        ("仿真当前 vs 仿真下发", STREAM_SIM_CURRENT, STREAM_SIM_COMMAND),
        ("仿真下发 vs 跟随下发", STREAM_SIM_COMMAND, STREAM_FOLLOW_COMMAND),
        ("跟随下发 vs 真机实际", STREAM_FOLLOW_COMMAND, STREAM_REAL_MEASURED),
        ("仿真下发 vs 真机实际", STREAM_SIM_COMMAND, STREAM_REAL_MEASURED),
    ]
    for arm in arms_seen:
        pair_lines = []
        for title, sa, sb in pairs:
            seq_a = valid_series.get((arm, sa))
            seq_b = valid_series.get((arm, sb))
            if not seq_a or not seq_b:
                continue
            sq_sum = [0.0] * 7
            peaks = [0.0] * 7
            matched = 0
            for t_s, qa in seq_a:
                qb = _nearest_valid_q(seq_b, t_s)
                if qb is None:
                    continue
                matched += 1
                for j in range(7):
                    diff = abs(qa[j] - qb[j])
                    sq_sum[j] += diff * diff
                    if diff > peaks[j]:
                        peaks[j] = diff
            if matched > 0:
                rms_max = max(math.sqrt(s / matched) for s in sq_sum)
                peak_max = max(peaks)
                worst_j = peaks.index(peak_max) + 1
                pair_lines.append(
                    f"    {title:18s}: 对齐样本={matched:4d} | 最大轴 RMS={math.degrees(rms_max):6.2f}° "
                    f"({rms_max:.4f} rad) | 峰值=J{worst_j} {math.degrees(peak_max):6.2f}° ({peak_max:.4f} rad)"
                )
        if pair_lines:
            lines.append(f"--- [{arm}] 同时间轴分段跟踪偏差 ---")
            lines.extend(pair_lines)
    return "\n".join(lines)


def build_plot_dataset(
    records: Sequence[Dict[str, Any]], arm_filter: Optional[str] = None
) -> Dict[str, Any]:
    """构建带缺帧/过期/断连断点的可视化数据结构（供 HTML 与 matplotlib 共用）。"""
    if not records:
        raise ValueError("输入文件没有有效关节流记录")
    _, paired = align_records(records)
    arms_present: List[str] = []
    for _, rec in paired:
        a = str(rec["arm"])
        if a not in arms_present:
            arms_present.append(a)
    target_arm = arm_filter or arms_present[0]
    if target_arm not in arms_present:
        raise ValueError(f"未找到臂 {target_arm!r} 的记录（可用：{arms_present}）")

    # 每个 stream 的折线点: [(t_s, q_or_none, state, seq)]
    # 遇到跳号缺帧或 valid=False 时插入 q=None 断点，确保曲线绝不跨缺帧/过期/断连伪连线
    curves: Dict[str, List[Dict[str, Any]]] = {s: [] for s in ALL_STREAMS}
    anomalies: List[Dict[str, Any]] = []
    last_seq: Dict[str, int] = {}
    last_t: Dict[str, float] = {}
    open_bad: Dict[str, Tuple[float, str]] = {}

    for t_s, rec in paired:
        if rec["arm"] != target_arm:
            continue
        stream = str(rec["stream"])
        seq = int(rec["seq"])
        valid = bool(rec["valid"])
        state = str(rec.get("state", ""))
        q = rec.get("q") if valid else None

        prev_seq = last_seq.get(stream)
        prev_t = last_t.get(stream, t_s)
        if prev_seq is not None and seq > prev_seq + 1:
            missing = seq - prev_seq - 1
            anomalies.append({
                "kind": "gap",
                "stream": stream,
                "t0": round(prev_t, 6),
                "t1": round(t_s, 6),
                "detail": f"{stream} 缺帧 {missing} 帧 (seq {prev_seq}->{seq})",
            })
            curves[stream].append({"t": round((prev_t + t_s) * 0.5, 6), "q": None, "state": "gap", "seq": seq})

        if not valid:
            curves[stream].append({"t": round(t_s, 6), "q": None, "state": state, "seq": seq})
            if state in ("stale", "disconnected", "send_failed", "fault", "hold"):
                cur_bad = open_bad.get(stream)
                if cur_bad is None:
                    open_bad[stream] = (t_s, state)
                elif cur_bad[1] != state:
                    anomalies.append({
                        "kind": cur_bad[1],
                        "stream": stream,
                        "t0": round(cur_bad[0], 6),
                        "t1": round(t_s, 6),
                        "detail": f"{stream}: {cur_bad[1]}",
                    })
                    open_bad[stream] = (t_s, state)
        else:
            cur_bad = open_bad.pop(stream, None)
            if cur_bad is not None:
                anomalies.append({
                    "kind": cur_bad[1],
                    "stream": stream,
                    "t0": round(cur_bad[0], 6),
                    "t1": round(t_s, 6),
                    "detail": f"{stream}: {cur_bad[1]}",
                })
            curves[stream].append({
                "t": round(t_s, 6),
                "q": [round(float(v), 6) for v in q],
                "state": state,
                "seq": seq,
            })

        last_seq[stream] = seq
        last_t[stream] = t_s

    end_t = max(last_t.values()) if last_t else 0.0
    for stream, (t0, state) in list(open_bad.items()):
        anomalies.append({
            "kind": state,
            "stream": stream,
            "t0": round(t0, 6),
            "t1": round(max(t0 + 0.01, end_t), 6),
            "detail": f"{stream}: {state}",
        })

    active_streams = [s for s in ALL_STREAMS if curves[s]]
    return {
        "arm": target_arm,
        "arms_available": arms_present,
        "t_min": 0.0,
        "t_max": round(max(end_t, 1e-3), 6),
        "streams": active_streams,
        "labels": STREAM_LABELS,
        "colors": STREAM_COLORS,
        "curves": {s: curves[s] for s in active_streams},
        "anomalies": anomalies,
        "summary": format_summary([r for _, r in paired if r["arm"] == target_arm]),
    }


def export_interactive_html(
    dataset: Dict[str, Any], out_path: str, joints: Sequence[int]
) -> None:
    """导出零外部依赖的自包含交互式四路（+跟随下发）叠图 HTML。"""
    payload_json = json.dumps(
        {**dataset, "joints": [int(j) for j in joints]},
        ensure_ascii=False,
        separators=(",", ":"),
    )
    html = f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8" />
<title>LiteArm VR 关节角时间轴叠图 ({dataset['arm']})</title>
<style>
  :root {{
    --bg: #0f172a; --panel: #1e293b; --border: #334155;
    --text: #e2e8f0; --muted: #94a3b8;
  }}
  * {{ box-sizing: border-box; }}
  body {{
    margin: 0; padding: 16px 20px; background: var(--bg); color: var(--text);
    font-family: system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
  }}
  h1 {{ font-size: 18px; margin: 0 0 8px 0; }}
  .toolbar {{
    display: flex; flex-wrap: wrap; gap: 14px; align-items: center;
    background: var(--panel); border: 1px solid var(--border);
    border-radius: 8px; padding: 10px 14px; margin-bottom: 12px; font-size: 13px;
  }}
  .toolbar label {{ display: inline-flex; align-items: center; gap: 5px; cursor: pointer; }}
  .swatch {{ width: 12px; height: 3px; display: inline-block; border-radius: 2px; }}
  button {{
    background: #3b82f6; color: white; border: none; border-radius: 5px;
    padding: 5px 10px; font-size: 12px; cursor: pointer;
  }}
  button:hover {{ background: #2563eb; }}
  .badge {{
    display: inline-flex; align-items: center; gap: 4px; font-size: 12px; color: var(--muted);
  }}
  .box {{ width: 10px; height: 10px; display: inline-block; border-radius: 2px; }}
  .chart-card {{
    background: var(--panel); border: 1px solid var(--border);
    border-radius: 8px; padding: 8px 12px; margin-bottom: 10px; position: relative;
  }}
  .chart-head {{
    display: flex; justify-content: space-between; font-size: 12px;
    color: var(--muted); margin-bottom: 4px;
  }}
  canvas {{ width: 100%; height: 150px; display: block; cursor: crosshair; }}
  pre.summary {{
    background: var(--panel); border: 1px solid var(--border);
    border-radius: 8px; padding: 12px; font-size: 12px; overflow-x: auto;
    color: #cbd5e1; line-height: 1.5;
  }}
</style>
</head>
<body>
<h1>LiteArm VR 多路关节角同时间轴对比 — 臂: <span id="arm-title"></span></h1>
<div class="toolbar" id="toolbar">
  <strong>信号流：</strong>
  <span id="stream-toggles"></span>
  <strong>单位：</strong>
  <label><input type="radio" name="unit" value="rad" checked /> rad</label>
  <label><input type="radio" name="unit" value="deg" /> deg (°)</label>
  <button id="reset-zoom">重置缩放 (拖拽图表可框选时间段)</button>
  <span class="badge"><span class="box" style="background:rgba(239,68,68,0.28)"></span>断连/发送失败</span>
  <span class="badge"><span class="box" style="background:rgba(245,158,11,0.28)"></span>过期 (stale)</span>
  <span class="badge"><span class="box" style="background:rgba(148,163,184,0.25)"></span>持位/故障</span>
  <span class="badge"><span class="box" style="border:1px dashed #f43f5e"></span>缺帧跳号 (gap)</span>
</div>
<div id="charts"></div>
<pre class="summary" id="summary"></pre>
<script>
const DATA = {payload_json};
document.getElementById("arm-title").textContent = DATA.arm;
document.getElementById("summary").textContent = DATA.summary;

const enabled = {{}};
DATA.streams.forEach(s => enabled[s] = true);
let unit = "rad";
let viewT0 = DATA.t_min;
let viewT1 = DATA.t_max;
let hoverT = null;

const togglesEl = document.getElementById("stream-toggles");
DATA.streams.forEach(s => {{
  const lbl = document.createElement("label");
  lbl.style.marginRight = "10px";
  const cb = document.createElement("input");
  cb.type = "checkbox"; cb.checked = true;
  cb.onchange = () => {{ enabled[s] = cb.checked; renderAll(); }};
  const sw = document.createElement("span");
  sw.className = "swatch"; sw.style.background = DATA.colors[s] || "#fff";
  lbl.appendChild(cb); lbl.appendChild(sw);
  lbl.appendChild(document.createTextNode(DATA.labels[s] || s));
  togglesEl.appendChild(lbl);
}});

document.querySelectorAll('input[name="unit"]').forEach(el => {{
  el.onchange = () => {{ unit = el.value; renderAll(); }};
}});
document.getElementById("reset-zoom").onclick = () => {{
  viewT0 = DATA.t_min; viewT1 = DATA.t_max; renderAll();
}};

const chartsEl = document.getElementById("charts");
const views = [];
DATA.joints.forEach(jIdx => {{
  const card = document.createElement("div");
  card.className = "chart-card";
  const head = document.createElement("div");
  head.className = "chart-head";
  const title = document.createElement("strong");
  title.style.color = "#f8fafc";
  title.textContent = "J" + jIdx;
  const readout = document.createElement("span");
  head.appendChild(title); head.appendChild(readout);
  const canvas = document.createElement("canvas");
  card.appendChild(head); card.appendChild(canvas);
  chartsEl.appendChild(card);
  views.push({{ jIdx: jIdx - 1, canvas, readout }});
}});

function scaleVal(v) {{ return unit === "deg" ? (v * 180 / Math.PI) : v; }}

function nearestAt(pts, t) {{
  let lo = 0, hi = pts.length - 1;
  if (hi < 0) return null;
  while (lo < hi) {{
    const mid = (lo + hi) >> 1;
    if (pts[mid].t < t) lo = mid + 1; else hi = mid;
  }}
  let best = pts[lo];
  if (lo > 0 && Math.abs(pts[lo - 1].t - t) < Math.abs(best.t - t)) best = pts[lo - 1];
  return Math.abs(best.t - t) <= Math.max(0.05, (viewT1 - viewT0) * 0.03) ? best : null;
}}

function attachInteractions(view) {{
  let dragStartX = null;
  const padL = 58, padR = 14;
  function xToT(clientX) {{
    const rect = view.canvas.getBoundingClientRect();
    const w = Math.max(1, rect.width - padL - padR);
    const ratio = Math.min(1, Math.max(0, (clientX - rect.left - padL) / w));
    return viewT0 + ratio * (viewT1 - viewT0);
  }}
  view.canvas.addEventListener("mousemove", e => {{
    hoverT = xToT(e.clientX);
    renderAll();
  }});
  view.canvas.addEventListener("mouseleave", () => {{ hoverT = null; renderAll(); }});
  view.canvas.addEventListener("mousedown", e => {{ dragStartX = e.clientX; }});
  window.addEventListener("mouseup", e => {{
    if (dragStartX === null) return;
    const dx = Math.abs(e.clientX - dragStartX);
    if (dx > 8) {{
      const ta = xToT(dragStartX), tb = xToT(e.clientX);
      viewT0 = Math.min(ta, tb); viewT1 = Math.max(ta, tb);
      if (viewT1 - viewT0 < 1e-4) viewT1 = viewT0 + 1e-4;
    }}
    dragStartX = null;
    renderAll();
  }});
}}
views.forEach(attachInteractions);

function renderOne(view) {{
  const canvas = view.canvas;
  const dpr = window.devicePixelRatio || 1;
  const rect = canvas.getBoundingClientRect();
  const W = Math.max(300, rect.width);
  const H = 150;
  if (canvas.width !== Math.round(W * dpr) || canvas.height !== Math.round(H * dpr)) {{
    canvas.width = Math.round(W * dpr);
    canvas.height = Math.round(H * dpr);
  }}
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, W, H);

  const padL = 58, padR = 14, padT = 10, padB = 22;
  const plotW = W - padL - padR, plotH = H - padT - padB;
  let yMin = Infinity, yMax = -Infinity;
  DATA.streams.forEach(s => {{
    if (!enabled[s]) return;
    const pts = DATA.curves[s] || [];
    for (let i = 0; i < pts.length; i++) {{
      const pt = pts[i];
      if (pt.t < viewT0 || pt.t > viewT1 || !pt.q) continue;
      const val = scaleVal(pt.q[view.jIdx]);
      if (val < yMin) yMin = val;
      if (val > yMax) yMax = val;
    }}
  }});
  if (!isFinite(yMin) || !isFinite(yMax)) {{ yMin = -1; yMax = 1; }}
  if (Math.abs(yMax - yMin) < 1e-4) {{ yMin -= 0.05; yMax += 0.05; }}
  const margin = (yMax - yMin) * 0.08;
  yMin -= margin; yMax += margin;

  const t2x = t => padL + ((t - viewT0) / Math.max(1e-9, viewT1 - viewT0)) * plotW;
  const v2y = v => padT + (1 - (v - yMin) / (yMax - yMin)) * plotH;

  // 背景网格
  ctx.strokeStyle = "#334155"; ctx.lineWidth = 1;
  ctx.fillStyle = "#94a3b8"; ctx.font = "11px monospace";
  for (let k = 0; k <= 3; k++) {{
    const v = yMin + (yMax - yMin) * (k / 3);
    const y = v2y(v);
    ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(W - padR, y); ctx.stroke();
    ctx.fillText(v.toFixed(unit === "deg" ? 1 : 3), 4, y + 4);
  }}
  for (let k = 0; k <= 5; k++) {{
    const t = viewT0 + (viewT1 - viewT0) * (k / 5);
    const x = t2x(t);
    ctx.fillText(t.toFixed(2) + "s", x - 14, H - 5);
  }}

  // 异常区间与缺帧标记
  DATA.anomalies.forEach(a => {{
    if (!enabled[a.stream] || a.t1 < viewT0 || a.t0 > viewT1) return;
    const x0 = Math.max(padL, t2x(a.t0)), x1 = Math.min(W - padR, t2x(a.t1));
    if (a.kind === "gap") {{
      ctx.save();
      ctx.strokeStyle = "#f43f5e"; ctx.setLineDash([4, 3]); ctx.lineWidth = 1.2;
      const xm = (x0 + x1) * 0.5;
      ctx.beginPath(); ctx.moveTo(xm, padT); ctx.lineTo(xm, padT + plotH); ctx.stroke();
      ctx.restore();
    }} else {{
      if (a.kind === "disconnected" || a.kind === "send_failed") ctx.fillStyle = "rgba(239,68,68,0.22)";
      else if (a.kind === "stale") ctx.fillStyle = "rgba(245,158,11,0.22)";
      else ctx.fillStyle = "rgba(148,163,184,0.18)";
      ctx.fillRect(x0, padT, Math.max(2, x1 - x0), plotH);
    }}
  }});

  // 各路折线（遇到 q=null 严格断开，不跨过期/断连/缺帧连线）
  DATA.streams.forEach(s => {{
    if (!enabled[s]) return;
    const pts = DATA.curves[s] || [];
    ctx.strokeStyle = DATA.colors[s] || "#fff";
    ctx.lineWidth = s === "real_measured" ? 2.0 : 1.5;
    ctx.beginPath();
    let penDown = false;
    for (let i = 0; i < pts.length; i++) {{
      const pt = pts[i];
      if (!pt.q) {{ penDown = false; continue; }}
      if (pt.t < viewT0 - 0.05 || pt.t > viewT1 + 0.05) continue;
      const x = t2x(pt.t), y = v2y(scaleVal(pt.q[view.jIdx]));
      if (!penDown) {{ ctx.moveTo(x, y); penDown = true; }}
      else ctx.lineTo(x, y);
    }}
    ctx.stroke();
  }});

  // 悬停十字线与读数
  if (hoverT !== null && hoverT >= viewT0 && hoverT <= viewT1) {{
    const hx = t2x(hoverT);
    ctx.save();
    ctx.strokeStyle = "#e2e8f0"; ctx.setLineDash([2, 2]);
    ctx.beginPath(); ctx.moveTo(hx, padT); ctx.lineTo(hx, padT + plotH); ctx.stroke();
    ctx.restore();
    const parts = ["t=" + hoverT.toFixed(3) + "s"];
    DATA.streams.forEach(s => {{
      if (!enabled[s]) return;
      const hit = nearestAt(DATA.curves[s] || [], hoverT);
      if (!hit) return;
      if (hit.q) {{
        const val = scaleVal(hit.q[view.jIdx]);
        parts.push(s + "=" + val.toFixed(unit === "deg" ? 2 : 4) + (unit === "deg" ? "°" : ""));
      }} else {{
        parts.push(s + "=[" + hit.state + "]");
      }}
    }});
    view.readout.textContent = parts.join("  |  ");
  }} else {{
    view.readout.textContent = "单位: " + unit;
  }}
}}

function renderAll() {{ views.forEach(renderOne); }}
window.addEventListener("resize", renderAll);
renderAll();
</script>
</body>
</html>
"""
    with open(out_path, "w", encoding="utf-8") as f:
        f.write(html)


def export_matplotlib_plot(
    dataset: Dict[str, Any],
    joints: Sequence[int],
    png_path: Optional[str] = None,
    show: bool = False,
) -> None:
    if not show:
        import matplotlib
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    n = len(joints)
    fig, axes = plt.subplots(n, 1, figsize=(12, max(2.2 * n, 5.0)), sharex=True)
    if n == 1:
        axes = [axes]

    for ax, j_num in zip(axes, joints):
        j_idx = j_num - 1
        for a in dataset["anomalies"]:
            if a["kind"] == "gap":
                ax.axvline((a["t0"] + a["t1"]) * 0.5, color="#e11d48",
                           linestyle="--", linewidth=0.9, alpha=0.7)
            else:
                color = ("#ef4444" if a["kind"] in ("disconnected", "send_failed")
                         else "#f59e0b" if a["kind"] == "stale" else "#94a3b8")
                ax.axvspan(a["t0"], a["t1"], color=color, alpha=0.16)

        for stream in dataset["streams"]:
            pts = dataset["curves"][stream]
            xs = [pt["t"] for pt in pts]
            ys = [float("nan") if pt["q"] is None else pt["q"][j_idx] for pt in pts]
            ax.plot(xs, ys, label=stream, color=STREAM_COLORS.get(stream), linewidth=1.4)
        ax.set_ylabel(f"J{j_num} (rad)")
        ax.grid(True, alpha=0.3)

    axes[0].set_title(f"LiteArm Joint Streams Overlay (arm={dataset['arm']})")
    axes[0].legend(loc="upper right", ncol=min(5, len(dataset["streams"])), fontsize=8)
    axes[-1].set_xlabel("Aligned Time (s)")
    fig.tight_layout()
    if png_path:
        fig.savefig(png_path, dpi=140)
    if show:
        plt.show()
    plt.close(fig)


def cmd_record(args: argparse.Namespace) -> int:
    if args.no_zenoh and not args.tcp:
        print("[录制] 未指定任何数据源（--no-zenoh 时必须至少提供一个 --tcp HOST:PORT）",
              file=sys.stderr, flush=True)
        return 2
    out_abs = os.path.abspath(args.out)
    out_dir = os.path.dirname(out_abs)
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)

    stop_evt = threading.Event()
    prev_handlers: Dict[int, Any] = {}
    if threading.current_thread() is threading.main_thread():
        def _request_stop(signum: int, _frame: Any) -> None:
            stop_evt.set()

        for sig in (signal.SIGINT, signal.SIGTERM):
            try:
                prev_handlers[sig] = signal.getsignal(sig)
                signal.signal(sig, _request_stop)
            except (OSError, ValueError):
                pass

    keys = args.key or [f"{PREFIX}/*/vr_joints"]
    sub = JointStreamSubscriber(
        zenoh_keys=keys,
        zenoh_enabled=not args.no_zenoh,
        zenoh_mode=args.zenoh_mode,
        zenoh_connect=args.zenoh_connect,
        zenoh_listen=args.zenoh_listen,
        tcp_endpoints=args.tcp,
    ).start()
    records: List[Dict[str, Any]] = []
    started = time.monotonic()
    dirty = False
    try:
        with open(args.out, "w", encoding="utf-8") as out_f:
            out_f.flush()
            print(f"[录制] 开始写入 {args.out}（Ctrl-C 停止）…", flush=True)
            try:
                while not stop_evt.is_set() and len(records) < args.max_lines:
                    if args.duration > 0 and (time.monotonic() - started) >= args.duration:
                        break
                    rec = sub.recv(timeout=0.1)
                    if rec is None:
                        if dirty:
                            out_f.flush()
                            dirty = False
                        continue
                    if args.arm and rec.get("arm") != args.arm:
                        continue
                    out_f.write(json.dumps(rec, separators=(",", ":")) + "\n")
                    records.append(rec)
                    dirty = True
                    if len(records) % 200 == 0:
                        out_f.flush()
                        dirty = False
            except KeyboardInterrupt:
                pass
            finally:
                # Drain any already-queued records before closing file on stop signal.
                while len(records) < args.max_lines:
                    rec = sub.recv(timeout=0.0)
                    if rec is None:
                        break
                    if args.arm and rec.get("arm") != args.arm:
                        continue
                    out_f.write(json.dumps(rec, separators=(",", ":")) + "\n")
                    records.append(rec)
                out_f.flush()
                sub.close()
    finally:
        for sig, handler in prev_handlers.items():
            try:
                signal.signal(sig, handler)
            except (OSError, ValueError):
                pass
    print(format_summary(records), flush=True)
    return 0


def cmd_replay(args: argparse.Namespace) -> int:
    records = load_jsonl(args.input)
    if not records:
        print("[回放] 输入文件无有效记录", file=sys.stderr)
        return 1
    _, paired = align_records(records)

    pub: Optional[AsyncJointPublisher] = None
    use_zenoh = not args.no_zenoh
    if use_zenoh or args.tcp_listen:
        first_arm_id = str(paired[0][1].get("arm_id") or DEFAULT_ARM_ID)
        pub = AsyncJointPublisher(
            arm_id=first_arm_id,
            zenoh_enabled=use_zenoh,
            zenoh_mode=args.zenoh_mode,
            zenoh_connect=args.zenoh_connect,
            zenoh_listen=args.zenoh_listen,
            tcp_listen=args.tcp_listen,
        ).start()

    speed = float(args.speed)
    t_start = time.monotonic()
    try:
        for rel_s, rec in paired:
            if speed > 0:
                target_s = t_start + rel_s / speed
                wait_s = target_s - time.monotonic()
                if wait_s > 0:
                    time.sleep(wait_s)
            now_ns = time.monotonic_ns()
            if pub is not None:
                pub.publish(
                    rec["stream"],
                    rec["arm"],
                    rec.get("q"),
                    valid=rec["valid"],
                    state=rec["state"],
                    arm_id=rec.get("arm_id"),
                    seq=rec["seq"],
                    ts_mono_ns=now_ns if speed > 0 else mono_s_to_ns(t_start + rel_s),
                    ts_kind=rec.get("ts_kind", "source"),
                    upstream_seq=rec.get("upstream_seq"),
                    hw_seq=rec.get("hw_seq"),
                    meta=rec.get("meta"),
                )
            if args.stdout:
                print(json.dumps(rec, separators=(",", ":")), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        if pub is not None:
            pub.close()
    print(f"[回放] 已完成 {len(paired)} 帧回放", flush=True)
    return 0


def cmd_summary(args: argparse.Namespace) -> int:
    records = load_jsonl(args.input)
    if args.arm:
        records = [r for r in records if r.get("arm") == args.arm]
    print(format_summary(records), flush=True)
    return 0 if records else 1


def _parse_joints(spec: str) -> List[int]:
    joints: List[int] = []
    for part in str(spec).split(","):
        part = part.strip().upper().lstrip("J")
        if not part:
            continue
        idx = int(part)
        if not 1 <= idx <= len(JOINT_NAMES):
            raise ValueError(f"关节序号必须在 1..7 内: {part!r}")
        if idx not in joints:
            joints.append(idx)
    return joints or list(range(1, 8))


def cmd_plot(args: argparse.Namespace) -> int:
    records = load_jsonl(args.input)
    dataset = build_plot_dataset(records, arm_filter=args.arm)
    joints = _parse_joints(args.joints)

    html_out = args.html
    if not html_out and not args.png and not args.show:
        base, _ = os.path.splitext(args.input)
        html_out = base + ".html"

    if html_out:
        export_interactive_html(dataset, html_out, joints)
        print(f"[叠图] 已导出交互式 HTML → {html_out}", flush=True)

    if args.png or args.show:
        export_matplotlib_plot(dataset, joints, png_path=args.png, show=args.show)
        if args.png:
            print(f"[叠图] 已导出 PNG → {args.png}", flush=True)

    print(dataset["summary"], flush=True)
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="多路关节角录制 / 回放 / 统计 / 叠图工具")
    sub = p.add_subparsers(dest="cmd", required=True)

    rec = sub.add_parser("record", help="实时订阅多路关节角并落盘为 JSONL")
    rec.add_argument("--out", required=True, help="输出 JSONL 文件路径")
    rec.add_argument("--key", action="append", default=None,
                     help=f"Zenoh 订阅 key（默认 {PREFIX}/*/vr_joints）")
    rec.add_argument("--zenoh-connect", default=",".join(DEFAULT_ZENOH_CONNECT))
    rec.add_argument("--zenoh-listen", default="")
    rec.add_argument("--zenoh-mode", choices=["peer", "client"], default=DEFAULT_ZENOH_MODE)
    rec.add_argument("--no-zenoh", action="store_true")
    rec.add_argument("--tcp", action="append", default=[], metavar="HOST:PORT")
    rec.add_argument("--arm", choices=["left", "right"], default=None)
    rec.add_argument("--duration", type=float, default=0.0)
    rec.add_argument("--max-lines", type=int, default=MAX_RECORD_LINES)

    rep = sub.add_parser("replay", help="按时间轴回放 JSONL 到 Zenoh / TCP / stdout")
    rep.add_argument("--in", dest="input", required=True, help="输入 JSONL 文件路径")
    rep.add_argument("--speed", type=float, default=1.0,
                     help="回放倍速（1.0=原速，0=不等待全速发出）")
    rep.add_argument("--zenoh-connect", default=",".join(DEFAULT_ZENOH_CONNECT))
    rep.add_argument("--zenoh-listen", default="")
    rep.add_argument("--zenoh-mode", choices=["peer", "client"], default=DEFAULT_ZENOH_MODE)
    rep.add_argument("--no-zenoh", action="store_true")
    rep.add_argument("--tcp-listen", default=None, metavar="HOST:PORT")
    rep.add_argument("--stdout", action="store_true", help="同时逐行打印到 stdout")

    sm = sub.add_parser("summary", help="打印多路关节角频率、缺帧/过期/断连与分段误差摘要")
    sm.add_argument("--in", dest="input", required=True, help="输入 JSONL 文件路径")
    sm.add_argument("--arm", choices=["left", "right"], default=None)

    pl = sub.add_parser("plot", help="在同一时间轴叠画选定关节的多路曲线并标注缺帧/过期/断连")
    pl.add_argument("--in", dest="input", required=True, help="输入 JSONL 文件路径")
    pl.add_argument("--arm", choices=["left", "right"], default=None,
                    help="要绘制的臂（默认取文件中的第一条活动臂）")
    pl.add_argument("--joints", default="1,2,3,4,5,6,7",
                    help="要绘制的关节号列表（如 1,2,4 或 J1,J7，默认 1..7）")
    pl.add_argument("--html", default=None, help="输出自包含交互式 HTML 路径")
    pl.add_argument("--png", default=None, help="可选：使用 matplotlib 输出 PNG 路径")
    pl.add_argument("--show", action="store_true", help="可选：打开 matplotlib 交互窗口")
    return p


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    if args.cmd == "record":
        return cmd_record(args)
    if args.cmd == "replay":
        return cmd_replay(args)
    if args.cmd == "summary":
        return cmd_summary(args)
    return cmd_plot(args)


if __name__ == "__main__":
    sys.exit(main())
