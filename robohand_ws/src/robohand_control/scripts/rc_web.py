#!/usr/bin/env python3
"""RoboHand web dashboard / remote control (drives only in MANUAL mode).

Single-file stdlib web UI — http.server + threading, no pip installs —
embedded in an rclpy node.  Serves a dark, phone-friendly dashboard on
http://0.0.0.0:8080/ with:

  * live mode badge (node subscribes /robot_mode latched; the browser
    polls GET /api/state),
  * MANUAL / AUTO buttons: MANUAL -> POST /api/mode; AUTO starts the demo
    mission (pick the object at B, place it at C) -> POST /api/mission,
  * a hold-to-drive pad (FWD / BACK / LEFT / RIGHT + STOP): the page
    posts {"x":..,"z":..} at ~10 Hz while a button is held and a zero
    command on release; a client-side speed selector (0.15 / 0.25 /
    0.4 m/s) scales x and z (z = 2x, capped at 1.2 rad/s),
  * safety: POST /api/cmd is refused with HTTP 409 while mode != manual
    (nothing is published), and a zero TwistStamped is auto-published if
    no command arrives for 0.8 s while in manual mode (dead-man), or as
    soon as the mode leaves manual.

Commands are queued by the HTTP handler threads and published by a
20 Hz timer on the main spin thread, so rclpy is never used off-thread.

Usage:
    ros2 run robohand_control rc_web.py [--port 8080]
    ros2 launch robohand_control rc.launch.py     # mode_manager + rc_web

API (JSON):
    GET  /api/state   -> {"mode": "...", "linear": 0.0, "angular": 0.0}
    GET  /api/health  -> {"ok": true}
    POST /api/mode    {"mode": "manual" | "auto"}
    POST /api/cmd     {"x": <m/s>, "z": <rad/s>}   (manual mode only)
    POST /api/manip   {"cmd": "gripper_open" | ...} (manual mode only)
    POST /api/mission {"bx","by","cx","cy"}  demo: pick at B, place at C
"""

import argparse
import json
import os
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String

DEFAULT_HOST = '0.0.0.0'
DEFAULT_PORT = 8080
TICK_PERIOD = 0.05          # s -> 20 Hz publisher/dead-man timer
CMD_TIMEOUT = 0.8           # s without a cmd while manual -> auto-stop
LINEAR_CAP = 0.60           # m/s (defensive clamp of client values)
ANGULAR_CAP = 1.20          # rad/s
VALID_MODES = ('manual', 'auto')
# keep in sync with manip_server.py (its VALID_COMMANDS is the authority)
VALID_MANIP = ('gripper_open', 'gripper_close',
               'arm_stow', 'arm_hover', 'arm_floor',
               'arm_lift', 'arm_deck', 'arm_deck_grasp')
# demo mission (POST /api/mission): pick the object at B, place it at C
MISSION_LOG = '/tmp/rc_mission.log'
DEFAULT_B = (1.5, -1.0)     # red cube in warehouse.sdf
DEFAULT_C = (3.0, -2.0)


# ============================================================ dashboard page
PAGE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no, viewport-fit=cover">
<title>RoboHand RC</title>
<style>
 :root{
   --bg:#0b0f14; --panel:#141a22; --line:#232c38;
   --text:#e8eef6; --dim:#8fa1b5;
   --manual:#ff9f43; --auto:#2ecc71; --accent:#4da3ff; --danger:#ff5b5b;
 }
 *{box-sizing:border-box;margin:0;padding:0;-webkit-user-select:none;user-select:none;-webkit-tap-highlight-color:transparent;}
 html,body{height:100%;overscroll-behavior:none;}
 body{
   background:radial-gradient(1200px 700px at 50% -10%, #16202c 0%, var(--bg) 60%);
   color:var(--text);
   font-family:system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;
   display:flex;flex-direction:column;align-items:center;
   padding:14px;gap:12px;min-height:100%;
 }
 header{width:100%;max-width:560px;display:flex;justify-content:space-between;align-items:center;gap:10px;}
 h1{font-size:19px;letter-spacing:.5px;}
 h1 span{color:var(--accent);}
 #conn{font-size:12px;color:var(--dim);}
 #modeBadge{
   padding:6px 14px;border-radius:999px;font-weight:700;font-size:13px;
   text-transform:uppercase;letter-spacing:1px;
   background:var(--panel);border:1px solid var(--line);color:var(--dim);
 }
 #modeBadge.manual{color:#1b1200;background:var(--manual);border-color:var(--manual);box-shadow:0 0 18px rgba(255,159,67,.35);}
 #modeBadge.auto{color:#04210f;background:var(--auto);border-color:var(--auto);box-shadow:0 0 18px rgba(46,204,113,.35);}
 .card{width:100%;max-width:560px;background:var(--panel);border:1px solid var(--line);border-radius:16px;padding:16px;}
 .card h2{font-size:11px;color:var(--dim);text-transform:uppercase;letter-spacing:1.5px;margin-bottom:12px;}
 .modeRow{display:flex;gap:12px;}
 .modeBtn{
   flex:1;padding:15px;font-size:16px;font-weight:700;border-radius:12px;
   border:1px solid var(--line);background:#0f141b;color:var(--text);cursor:pointer;
 }
 .modeBtn:active{transform:scale(.98);}
 .modeBtn.on-manual{background:var(--manual);color:#1b1200;border-color:var(--manual);}
 .modeBtn.on-auto{background:var(--auto);color:#04210f;border-color:var(--auto);}
 .pad{display:grid;grid-template-columns:repeat(3,1fr);gap:12px;transition:opacity .15s;}
 .pad .ghost{visibility:hidden;}
 .dbtn{
   padding:26px 6px;font-size:16px;font-weight:700;border-radius:14px;
   border:1px solid var(--line);background:#10161e;color:var(--text);
   cursor:pointer;touch-action:none;transition:transform .05s,background .1s;
 }
 .dbtn:active{background:var(--accent);color:#04121f;transform:scale(.97);}
 .dbtn.stop{background:#2a1215;color:var(--danger);border-color:#40202a;}
 .dbtn.stop:active{background:var(--danger);color:#fff;}
 .disabled{opacity:.3;pointer-events:none;filter:grayscale(.6);}
 .speeds{display:flex;gap:10px;}
 .spd{
   flex:1;padding:13px 6px;border-radius:12px;border:1px solid var(--line);
   background:#0f141b;color:var(--dim);font-size:13px;font-weight:700;cursor:pointer;
 }
 .spd.on{background:var(--accent);color:#04121f;border-color:var(--accent);}
 .armGrid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;}
 .armGrid .spd{padding:11px 4px;font-size:12px;}
 .spd:disabled,.spd.busy{opacity:.4;pointer-events:none;}
 #hint{min-height:18px;margin-top:10px;font-size:13px;color:var(--manual);text-align:center;}
 .pts{display:flex;flex-wrap:wrap;gap:8px 14px;margin-bottom:10px;font-size:12px;color:var(--dim);}
 .pt{display:flex;align-items:center;gap:5px;}
 .pts input{width:64px;background:#0b0f14;border:1px solid var(--line);border-radius:7px;color:var(--text);padding:6px 6px;font-size:13px;font-variant-numeric:tabular-nums;}
 .pts input:focus{outline:none;border-color:var(--accent);}
 #missionState{min-height:16px;margin-top:8px;font-size:12px;color:var(--accent);text-align:center;font-variant-numeric:tabular-nums;}
 .modeBtn:disabled{opacity:.4;pointer-events:none;}
 #readout{display:flex;justify-content:space-between;margin-top:10px;font-size:13px;color:var(--dim);font-variant-numeric:tabular-nums;}
 #readout b{color:var(--text);font-weight:600;}
 footer{font-size:11px;color:var(--dim);text-align:center;line-height:1.5;}
</style>
</head>
<body>
 <header>
   <h1>RoboHand <span>RC</span></h1>
   <span id="conn">connecting&hellip;</span>
   <span id="modeBadge">?</span>
 </header>

 <div class="card">
   <h2>Demo &mdash; AUTO runs the mission</h2>
   <p style="font-size:12px;color:var(--dim);margin-bottom:8px;">
     Press <b>AUTO</b>: drive to <b>B</b>, pick the object, carry it to
     <b>C</b>, place it. Back to MANUAL when finished.
   </p>
   <div class="pts">
     <span class="pt">B&nbsp;pick
       <input id="bx" type="number" step="0.1" value="1.5">
       <input id="by" type="number" step="0.1" value="-1.0">
     </span>
     <span class="pt">C&nbsp;place
       <input id="cx" type="number" step="0.1" value="3.0">
       <input id="cy" type="number" step="0.1" value="-2.0">
     </span>
   </div>
   <div class="modeRow">
     <button class="modeBtn" id="btnManual">MANUAL</button>
     <button class="modeBtn" id="btnAuto" title="Run the demo mission: pick the object at B, place it at C">AUTO &#9654;</button>
   </div>
   <p id="missionState">mission: idle</p>
 </div>

 <div class="card">
   <h2>Drive &mdash; hold to move</h2>
   <div class="pad disabled" id="pad">
     <div class="ghost"></div>
     <button class="dbtn" id="fwd">&#9650; FWD</button>
     <div class="ghost"></div>
     <button class="dbtn" id="left">&#9664; LEFT</button>
     <button class="dbtn stop" id="stop">STOP</button>
     <button class="dbtn" id="right">RIGHT &#9654;</button>
     <div class="ghost"></div>
     <button class="dbtn" id="back">&#9660; BACK</button>
     <div class="ghost"></div>
   </div>
   <p id="hint"></p>
 </div>

 <div class="card">
   <h2>Speed</h2>
   <div class="speeds">
     <button class="spd" data-s="0.15">SLOW 0.15</button>
     <button class="spd on" data-s="0.25">NORMAL 0.25</button>
     <button class="spd" data-s="0.4">FAST 0.40</button>
   </div>
   <div id="readout">
     <span>linear <b id="rl">0.00</b> m/s</span>
     <span>angular <b id="ra">0.00</b> rad/s</span>
   </div>
 </div>

 <div class="card disabled" id="manipCard">
   <h2>Gripper</h2>
   <div class="speeds">
     <button class="spd manip" data-cmd="gripper_open">&#9995; OPEN</button>
     <button class="spd manip" data-cmd="gripper_close">&#9994; CLOSE</button>
   </div>
   <h2 style="margin-top:14px;">Arm &mdash; where should it go?</h2>
   <div class="armGrid">
     <button class="spd manip" data-cmd="arm_stow" title="Fold the arm straight up — the safe position for driving">&#8679; PARK UP</button>
     <button class="spd manip" data-cmd="arm_lift" title="Raise the held object up, clear of the cargo deck rails">&#8679; RAISE UP</button>
     <button class="spd manip" data-cmd="arm_hover" title="Hover 10 cm above the box on the floor, ready to grab">ABOVE BOX</button>
     <button class="spd manip" data-cmd="arm_floor" title="Lower the open jaws around the box on the floor">&#8681; ONTO BOX</button>
     <button class="spd manip" data-cmd="arm_deck" title="Swing over the cargo deck, ready to drop or pick">OVER DECK</button>
     <button class="spd manip" data-cmd="arm_deck_grasp" title="Lower the jaws around the box sitting on the cargo deck">&#8681; ON DECK</button>
   </div>
   <p id="mhint" style="min-height:16px;margin-top:8px;font-size:12px;color:var(--dim);text-align:center;"></p>
 </div>

 <footer>
   TwistStamped &rarr; /diff_drive_controller/cmd_vel &middot; String &rarr; /manip_cmd<br>
   hold-to-drive &middot; 0.8 s dead-man stop &middot; drive + arm refused unless MANUAL
 </footer>

<script>
 'use strict';
 var speed = 0.25;            // m/s, scaled client-side
 var mode = 'unknown';
 var hold = null;             // setInterval handle while a pad key is held
 var hintT = null;

 function el(id){ return document.getElementById(id); }

 function hint(msg, keep){
   el('hint').textContent = msg;
   clearTimeout(hintT);
   if (!keep) hintT = setTimeout(function(){ el('hint').textContent = ''; }, 3000);
 }

 function post(path, body){
   return fetch(path, {
     method: 'POST',
     headers: {'Content-Type': 'application/json'},
     body: JSON.stringify(body)
   });
 }

 function setMode(m){
   post('/api/mode', {mode: m}).then(function(r){
     if (r.ok){ hint('requested ' + m.toUpperCase()); setTimeout(refresh, 200); }
     else hint('mode request rejected');
   }).catch(function(){ hint('connection lost'); });
 }

 function sendCmd(x, z){
   post('/api/cmd', {x: x, z: z}).then(function(r){
     if (r.status === 409){ dropHold(); hint('AUTO mode \\u2014 press MANUAL to take control', true); }
     else if (!r.ok) hint('drive refused (' + r.status + ')');
   }).catch(function(){ hint('connection lost'); dropHold(); });
 }

 function dropHold(){ if (hold){ clearInterval(hold); hold = null; } }

 // unit direction * selected speed; angular = 2x linear (server clamps)
 function startHold(ux, uz){
   if (mode !== 'manual'){ hint('AUTO mode \\u2014 press MANUAL to take control', true); return; }
   dropHold();
   var x = ux * speed;
   var z = uz * Math.min(1.2, 2 * speed);
   sendCmd(x, z);
   hold = setInterval(function(){ sendCmd(x, z); }, 100);   // ~10 Hz while held
 }

 function release(){
   var wasHeld = hold !== null;
   dropHold();
   if (wasHeld) sendCmd(0, 0);
 }

 function bindDrive(id, ux, uz){
   var b = el(id);
   function down(e){ e.preventDefault(); startHold(ux, uz); }
   function up(e){ e.preventDefault(); release(); }
   b.addEventListener('mousedown', down);
   b.addEventListener('touchstart', down, {passive: false});
   b.addEventListener('mouseup', up);
   b.addEventListener('mouseleave', up);
   b.addEventListener('touchend', up);
   b.addEventListener('touchcancel', up);
   b.addEventListener('contextmenu', function(e){ e.preventDefault(); });
 }

 function refresh(){
   fetch('/api/state').then(function(r){ return r.json(); }).then(function(s){
     mode = s.mode || 'unknown';
     el('conn').textContent = 'connected';
     el('conn').style.color = 'var(--auto)';
     var badge = el('modeBadge');
     badge.textContent = mode.toUpperCase();
     badge.className = mode === 'manual' ? 'manual' : (mode === 'auto' ? 'auto' : '');
     el('btnManual').className = 'modeBtn' + (mode === 'manual' ? ' on-manual' : '');
     el('btnAuto').className = 'modeBtn' + (mode === 'auto' ? ' on-auto' : '');
     el('pad').className = 'pad' + (mode === 'manual' ? '' : ' disabled');
     var mc = el('manipCard');
     if (mc) mc.className = 'card' + (mode === 'manual' ? '' : ' disabled');
     var ms = s.mission || {status: 'idle', detail: ''};
     var running = ms.status === 'running';
     var mst = el('missionState');
     mst.textContent = 'mission: ' + ms.status + (ms.detail ? ' \\u2014 ' + ms.detail : '');
     mst.style.color = ms.status === 'failed' ? 'var(--danger)'
                    : running ? 'var(--manual)' : 'var(--accent)';
     el('btnAuto').disabled = running;
     el('btnManual').disabled = running;
     el('rl').textContent = Number(s.linear || 0).toFixed(2);
     el('ra').textContent = Number(s.angular || 0).toFixed(2);
     if (mode !== 'manual') dropHold();
   }).catch(function(){
     el('conn').textContent = 'connection lost';
     el('conn').style.color = 'var(--danger)';
   });
 }

 bindDrive('fwd', 1, 0);
 bindDrive('back', -1, 0);
 bindDrive('left', 0, 1);
 bindDrive('right', 0, -1);

 var sb = el('stop');
 function stopNow(e){ e.preventDefault(); dropHold(); sendCmd(0, 0); }
 sb.addEventListener('mousedown', stopNow);
 sb.addEventListener('touchstart', stopNow, {passive: false});
 sb.addEventListener('contextmenu', function(e){ e.preventDefault(); });

 el('btnManual').addEventListener('click', function(){ setMode('manual'); });
 el('btnAuto').addEventListener('click', startMission);

 function startMission(){
   var b = {bx: parseFloat(el('bx').value), by: parseFloat(el('by').value),
            cx: parseFloat(el('cx').value), cy: parseFloat(el('cy').value)};
   for (var k in b){
     if (isNaN(b[k])){ hint('enter B (pick) and C (place) coordinates'); return; }
   }
   post('/api/mission', b).then(function(r){
     if (r.ok){ hint('mission started \\u2014 driving to B'); setTimeout(refresh, 300); }
     else r.json().then(function(j){ hint(j.error || ('mission refused (' + r.status + ')')); })
                  .catch(function(){ hint('mission refused (' + r.status + ')'); });
   }).catch(function(){ hint('connection lost'); });
 }

 Array.prototype.forEach.call(document.querySelectorAll('.spd:not(.manip)'), function(b){
   b.addEventListener('click', function(){
     speed = parseFloat(b.dataset.s);
     Array.prototype.forEach.call(document.querySelectorAll('.spd:not(.manip)'), function(o){ o.className = 'spd'; });
     b.className = 'spd on';
   });
 });

 // ---- arm / gripper (manual mode only; server enforces too) ----
 var MANIP_NAMES = {
   gripper_open: 'opening gripper', gripper_close: 'closing gripper',
   arm_stow: 'parking arm up', arm_lift: 'raising arm up',
   arm_hover: 'moving above the box', arm_floor: 'lowering onto the box',
   arm_deck: 'swinging over the deck', arm_deck_grasp: 'lowering onto the deck box'
 };
 function manipHint(msg){
   var h = el('mhint'); if (!h) return;
   h.textContent = msg;
   setTimeout(function(){ if (h.textContent === msg) h.textContent = ''; }, 3000);
 }
 Array.prototype.forEach.call(document.querySelectorAll('.manip'), function(b){
   b.addEventListener('click', function(){
     if (mode !== 'manual'){ manipHint('AUTO mode \u2014 arm/gripper locked'); return; }
     b.classList.add('busy');
     post('/api/manip', {cmd: b.dataset.cmd}).then(function(r){
       b.classList.remove('busy');
       if (r.status === 409) manipHint('AUTO mode \u2014 arm/gripper locked');
       else if (!r.ok) manipHint('refused (' + r.status + ')');
       else manipHint((MANIP_NAMES[b.dataset.cmd] || b.dataset.cmd) + ' \u2026');
     }).catch(function(){ b.classList.remove('busy'); manipHint('connection lost'); });
   });
 });

 // best-effort stop when the tab goes away
 function bail(){ dropHold(); sendCmd(0, 0); }
 window.addEventListener('pagehide', bail);
 document.addEventListener('visibilitychange', function(){ if (document.hidden) bail(); });

 refresh();
 setInterval(refresh, 500);
</script>
</body>
</html>
"""


# ============================================================ HTTP plumbing
class DashboardServer(ThreadingHTTPServer):
    """HTTP server that keeps a back-reference to the ROS node and stays
    quiet when a phone/browser drops a keep-alive connection."""

    node = None
    allow_reuse_address = True

    def handle_error(self, request, client_address):
        exc = sys.exc_info()[1]
        if isinstance(exc, (BrokenPipeError, ConnectionResetError)):
            return
        super().handle_error(request, client_address)


class DashboardHandler(BaseHTTPRequestHandler):
    """Serves the single page and the tiny JSON API."""

    protocol_version = 'HTTP/1.1'

    @property
    def node(self):
        return self.server.node

    def log_message(self, fmt, *args):
        pass        # keep the console for ROS logging only

    # --------------------------------------------------------- responses
    def _send(self, code: int, data: bytes, ctype: str):
        try:
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _json(self, code: int, obj):
        self._send(code, json.dumps(obj).encode('utf-8'),
                   'application/json; charset=utf-8')

    def _body(self):
        n = int(self.headers.get('Content-Length') or 0)
        raw = self.rfile.read(n) if n > 0 else b'{}'
        return json.loads(raw.decode('utf-8'))

    # ------------------------------------------------------------- verbs
    def do_GET(self):
        path = self.path.split('?', 1)[0]
        if path in ('/', '/index.html'):
            self._send(200, PAGE.encode('utf-8'),
                       'text/html; charset=utf-8')
        elif path == '/api/state':
            with self.node.lock:
                state = {
                    'mode': self.node.mode,
                    'linear': round(self.node.linear, 3),
                    'angular': round(self.node.angular, 3),
                    'mission': {'status': self.node.mission_status,
                                'detail': self.node.mission_detail},
                }
            self._json(200, state)
        elif path == '/api/health':
            self._json(200, {'ok': True})
        else:
            self._json(404, {'error': 'not found'})

    def do_POST(self):
        path = self.path.split('?', 1)[0]
        try:
            body = self._body()
        except (ValueError, UnicodeDecodeError):
            self._json(400, {'error': 'invalid JSON body'})
            return
        if not isinstance(body, dict):
            self._json(400, {'error': 'JSON object expected'})
            return

        if path == '/api/mode':
            req = str(body.get('mode', '')).strip().lower()
            if req not in VALID_MODES:
                self._json(400, {'error': 'mode must be manual or auto'})
                return
            with self.node.lock:
                self.node.pending_mode = req
            self._json(200, {'ok': True, 'mode': req})

        elif path == '/api/cmd':
            try:
                x = float(body.get('x', 0.0))
                z = float(body.get('z', 0.0))
            except (TypeError, ValueError):
                self._json(400, {'error': 'x and z must be numbers'})
                return
            with self.node.lock:
                if self.node.mode != 'manual':
                    refused = True
                else:
                    refused = False
                    x = max(-LINEAR_CAP, min(LINEAR_CAP, x))
                    z = max(-ANGULAR_CAP, min(ANGULAR_CAP, z))
                    self.node.pending_cmd = (x, z)
                    self.node.last_cmd_time = time.monotonic()
                    self.node.had_cmd = True
                    self.node.linear = x
                    self.node.angular = z
            if refused:
                # exact contract: never publish outside manual mode
                self._json(409, {'error': 'not in manual mode'})
            else:
                self._json(200, {'ok': True})

        elif path == '/api/manip':
            cmd = str(body.get('cmd', '')).strip().lower()
            if cmd not in VALID_MANIP:
                self._json(400, {'error': f'unknown cmd, want one of '
                                          f'{sorted(VALID_MANIP)}'})
                return
            with self.node.lock:
                if self.node.mode != 'manual':
                    refused = True
                else:
                    refused = False
                    self.node.pending_manip = cmd
            if refused:
                self._json(409, {'error': 'not in manual mode'})
            else:
                self._json(200, {'ok': True})

        elif path == '/api/mission':
            # demo: pick the object at B, carry it to C, place it there
            try:
                bx = float(body.get('bx', DEFAULT_B[0]))
                by = float(body.get('by', DEFAULT_B[1]))
                cx = float(body.get('cx', DEFAULT_C[0]))
                cy = float(body.get('cy', DEFAULT_C[1]))
            except (TypeError, ValueError):
                self._json(400, {'error': 'bx/by/cx/cy must be numbers'})
                return
            err = self.node.mission_start(bx, by, cx, cy)
            if err:
                code = 409 if 'running' in err else 500
                self._json(code, {'error': err})
            else:
                self._json(200, {'ok': True,
                                 'b': [bx, by], 'c': [cx, cy]})

        else:
            self._json(404, {'error': 'not found'})


# ============================================================ ROS node
class RcWeb(Node):
    """ROS node with an embedded HTTP dashboard on 0.0.0.0:8080."""

    def __init__(self, port: int = DEFAULT_PORT):
        super().__init__('rc_web')
        self.port = port
        self.lock = threading.Lock()

        self.mode = 'unknown'        # until the first /robot_mode arrives
        self.linear = 0.0            # last commanded speeds (readout)
        self.angular = 0.0
        self.pending_cmd = None      # queued (x, z) from an HTTP thread
        self.pending_mode = None     # queued mode request from HTTP thread
        self.pending_manip = None    # queued arm/gripper cmd from HTTP
        self.mission_proc = None     # pick-and-place demo subprocess
        self.mission_status = 'idle'     # idle | running | done | failed
        self.mission_detail = ''         # live phase / exit summary
        self._mission_polls = 0
        self.last_cmd_time = 0.0     # monotonic time of the last accepted cmd
        self.had_cmd = False
        self.moving = False          # last published cmd was non-zero

        self.cmd_pub = self.create_publisher(
            TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        self.mode_set_pub = self.create_publisher(
            String, '/robot_mode_set', 10)
        # one-shot arm/gripper commands -> manip_server (mode-gated there too)
        self.manip_pub = self.create_publisher(String, '/manip_cmd', 10)
        # transient_local: pick up mode_manager's latched value at once
        self.create_subscription(
            String, '/robot_mode', self._on_mode,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(TICK_PERIOD, self._tick)

    # ---------------------------------------------------------- callbacks
    def _on_mode(self, msg: String):
        m = (msg.data or '').strip().lower()
        with self.lock:
            if m == self.mode:
                return
            prev, self.mode = self.mode, m
        if prev == 'unknown':
            self.get_logger().info(f'mode: {m} (initial)')
        else:
            self.get_logger().info(f'mode {prev} -> {m}')

    # ------------------------------------------- main-thread publishing
    def _publish_twist(self, x: float, z: float):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = float(x)
        msg.twist.angular.z = float(z)
        self.cmd_pub.publish(msg)

    # ------------------------------------------------------ demo mission
    @staticmethod
    def _log_tail(lines: int = 1) -> str:
        try:
            with open(MISSION_LOG, 'r', errors='replace') as f:
                kept = [ln.strip() for ln in f if ln.strip()]
        except OSError:
            return ''
        return ' | '.join(kept[-lines:])[-300:]

    def mission_start(self, bx: float, by: float,
                      cx: float, cy: float):
        """Spawn the pick -> carry -> place demo (object at B, drop at C).
        Returns an error string (HTTP 409/500) or None on success."""
        with self.lock:
            if (self.mission_proc is not None
                    and self.mission_proc.poll() is None):
                return 'mission already running'
            try:
                log = open(MISSION_LOG, 'w')
            except OSError as e:
                return f'cannot open mission log: {e}'
            env = dict(os.environ, PYTHONUNBUFFERED='1')
            try:
                proc = subprocess.Popen(
                    ['ros2', 'run', 'robohand_control',
                     'pick_carry_demo.py',
                     f'{cx:g}', f'{cy:g}',
                     '--pick', f'{bx:g}', f'{by:g}',
                     '--ros-args', '-p', 'use_sim_time:=true'],
                    stdout=log, stderr=subprocess.STDOUT, text=True,
                    env=env)
            except OSError as e:
                log.close()
                return f'cannot start mission: {e}'
            log.close()
            self.mission_proc = proc
            self.mission_status = 'running'
            self.mission_detail = (f'pick at B ({bx:g}, {by:g}) -> '
                                   f'place at C ({cx:g}, {cy:g})')
            self._mission_polls = 0
        self.get_logger().info(
            f'mission started: B ({bx:g}, {by:g}) -> C ({cx:g}, {cy:g}) '
            f'pid={proc.pid}')
        return None

    def _poll_mission(self):
        """Track the demo subprocess: live phase while it runs, result after."""
        with self.lock:
            proc = self.mission_proc
            status = self.mission_status
        if proc is None or status != 'running':
            return
        rc = proc.poll()
        self._mission_polls += 1
        if rc is None:
            if self._mission_polls % 40 == 0:      # ~2 Hz status refresh
                tail = self._log_tail(1)
                if tail:
                    with self.lock:
                        self.mission_detail = tail
            return
        tail = self._log_tail(3)
        with self.lock:
            self.mission_status = 'done' if rc == 0 else 'failed'
            self.mission_detail = tail or f'exit code {rc}'
        if rc == 0:
            self.get_logger().info(f'mission finished OK: {tail}')
        else:
            self.get_logger().error(f'mission FAILED (exit {rc}): {tail}')

    def _tick(self):
        """Consume commands queued by HTTP threads, flush mode requests,
        and enforce the 0.8 s dead-man stop — all on the spin thread."""
        with self.lock:
            cmd = self.pending_cmd
            self.pending_cmd = None
            req = self.pending_mode
            self.pending_mode = None
            manip = self.pending_manip
            self.pending_manip = None
            mode = self.mode
            moving = self.moving
            stale = (self.had_cmd and
                     time.monotonic() - self.last_cmd_time > CMD_TIMEOUT)

        if req is not None:
            msg = String()
            msg.data = req
            self.mode_set_pub.publish(msg)
            self.get_logger().info(f'mode request -> {req}')

        if manip is not None:
            # already mode-checked by the HTTP handler (409 otherwise)
            msg = String()
            msg.data = manip
            self.manip_pub.publish(msg)
            self.get_logger().info(f'manip -> {manip}')

        if cmd is not None and mode == 'manual':
            self._publish_twist(*cmd)
            with self.lock:
                self.moving = cmd != (0.0, 0.0)
        else:
            if cmd is not None:
                # mode flipped between POST and this tick: drop the cmd
                with self.lock:
                    self.linear = 0.0
                    self.angular = 0.0
            if moving and (mode != 'manual' or stale):
                reason = (f'mode is {mode}' if mode != 'manual'
                          else f'no cmd for {CMD_TIMEOUT:.1f} s')
                self._publish_twist(0.0, 0.0)
                with self.lock:
                    self.moving = False
                    self.linear = 0.0
                    self.angular = 0.0
                self.get_logger().warning(f'auto-stop: {reason}')

        self._poll_mission()

    def stop_now(self):
        """Best-effort stop on shutdown — only if this node actually owns
        a non-zero command (moving is only ever set in manual mode)."""
        with self.lock:
            moving = self.moving
        if not moving:
            return
        try:
            for _ in range(3):
                self._publish_twist(0.0, 0.0)
                rclpy.spin_once(self, timeout_sec=0.1)
        except Exception:
            pass


def main():
    parser = argparse.ArgumentParser(
        description='RoboHand web dashboard / remote control')
    parser.add_argument('--port', type=int, default=DEFAULT_PORT,
                        help=f'HTTP port (default {DEFAULT_PORT})')
    # launch passes `--ros-args -r __node:=rc_web --params-file ...`;
    # argparse must not see it (rclpy.init() strips ROS args itself).
    argv = sys.argv[1:]
    if '--ros-args' in argv:
        argv = argv[:argv.index('--ros-args')]
    args = parser.parse_args(argv)

    rclpy.init()
    node = RcWeb(port=args.port)

    try:
        httpd = DashboardServer((DEFAULT_HOST, node.port), DashboardHandler)
    except OSError as e:
        node.get_logger().error(
            f'cannot bind {DEFAULT_HOST}:{node.port} — {e}')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        return 1
    httpd.node = node

    # daemon thread: dies with the process; main thread runs rclpy.spin()
    server_thread = threading.Thread(
        target=httpd.serve_forever, name='rc_web_http', daemon=True)
    server_thread.start()
    node.get_logger().info(
        f'dashboard listening on http://{DEFAULT_HOST}:{node.port}/')

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        httpd.shutdown()
        httpd.server_close()
        node.stop_now()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
