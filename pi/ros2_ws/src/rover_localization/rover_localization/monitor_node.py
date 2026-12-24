"""Live web monitor of GNSS, compass and localization: http://<Pi>:8080/

Python standard library only (http.server). The page polls /data.json twice a second.
Values older than 3 s are shown greyed out as stale.

Publishes pi/monitor_url (std_msgs/String, latched): one URL per IPv4 address of the Pi and line,
so that the phone app can open the page without typing an address.
"""
import csv
import io
import json
import math
import os
import subprocess
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rover_interfaces.msg import (CompassReading, GnssCompassStatus, GnssStatus,
                                  LocalizationStatus)
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .core import circular_mean, wrap180

FIELDS = {
    'gnss': ('rtk', 'fix_type', 'num_sv', 'lat_deg', 'lon_deg', 'height_m', 'h_msl_m',
             'h_acc_m', 'v_acc_m', 'ground_speed_mps', 'heading_motion_deg', 'rtcm_age_s',
             'rtcm_bytes'),
    'compass': ('true_heading_deg', 'magnetic_heading_deg', 'declination_deg', 'mount_yaw_deg',
                'roll_deg', 'pitch_deg', 'field_norm', 'field_ratio', 'dip_deg', 'disturbed'),
    'gc': ('state', 'rtk', 'h_acc_m', 'gnss_age_s', 'heading_deg', 'heading_sigma_deg',
           'heading_source', 'compass_heading_deg', 'compass_disturbed', 'compass_bias_deg',
           'bias_samples', 'track_heading_deg', 'track_age_s'),
    'phone': ('map_epoch', 'state', 'heading_source', 'theta_deg', 'theta_sigma_deg',
              'theta_trajectory_deg', 'theta_witmotion_deg', 'theta_phone_compass_deg',
              'trajectory_span_m', 'position_sigma_m', 'gnss_age_s', 'rtk'),
}


def clean(v):
    if isinstance(v, float) and not math.isfinite(v):
        return None
    return v


def ipv4_addresses():
    """IPv4 addresses of this machine, without loopback."""
    try:
        out = subprocess.run(['ip', '-j', '-4', 'addr', 'show', 'up'], capture_output=True,
                             timeout=3, check=True).stdout
        return [a['local'] for i in json.loads(out) for a in i.get('addr_info', [])
                if not a['local'].startswith('127.')]
    except (OSError, subprocess.SubprocessError, ValueError, KeyError):
        return []


class MonitorNode(Node):
    def __init__(self):
        super().__init__('monitor')
        self._port = self.declare_parameter('port', 8080).value
        self._lock = threading.Lock()
        self._data = {}
        self._track = []          # recent (e, n) of localization/pose
        self._last_track_t = 0.0
        self._compass_buf = deque()   # (time, true heading, field ratio) of the last 5 s
        self._marks = []              # heading check: reference direction vs compass
        subs = [(GnssStatus, 'gnss/status', 'gnss'), (CompassReading, 'compass/reading', 'compass'),
                (GnssCompassStatus, 'localization/gnss_compass_status', 'gc'),
                (LocalizationStatus, 'localization/status', 'phone')]
        for typ, topic, key in subs:
            self.create_subscription(typ, topic, lambda m, k=key: self._store(k, m), 10)
        self.create_subscription(NavSatFix, 'localization/fix', self._on_fix, 10)
        self.create_subscription(PoseStamped, 'localization/pose', self._on_pose, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'map/status', self._on_map_status, latched)
        self._pub_url = self.create_publisher(String, 'pi/monitor_url', latched)
        self._urls = None
        self.create_timer(10.0, self._publish_url)      # the address can change with the Wi-Fi
        self._map_cli = {k: self.create_client(Trigger, f'map/{k}') for k in ('start', 'stop')}
        self._map_track = {'path': None, 'offset': 0, 'rows': []}   # cached track.csv

        node = self

        class Handler(BaseHTTPRequestHandler):
            def do_POST(self):
                from urllib.parse import parse_qs, urlparse
                url = urlparse(self.path)
                q = parse_qs(url.query)
                if url.path == '/mark':
                    try:
                        result = node.mark(float(q['ref'][0]))
                    except (KeyError, ValueError):
                        result = {'error': 'ref (degrees) is required'}
                elif url.path == '/clear':
                    result = node.clear_marks()
                elif url.path in ('/map/start', '/map/stop'):
                    result = node.map_command(url.path[5:])
                else:
                    self.send_error(404)
                    return
                body = json.dumps(result).encode()
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                if self.path.startswith('/data.json'):
                    body = json.dumps(node.snapshot()).encode()
                    ctype = 'application/json'
                elif self.path.startswith('/map.json'):
                    from urllib.parse import parse_qs, urlparse
                    q = parse_qs(urlparse(self.path).query)
                    try:
                        start = int(q.get('from', ['0'])[0])
                    except ValueError:
                        start = 0
                    body = json.dumps(node.map_track(start)).encode()
                    ctype = 'application/json'
                elif self.path in ('/', '/index.html'):
                    init = json.dumps(node.snapshot()).replace('</', '<\\/')
                    body = PAGE.replace('/*INIT*/null', init).encode()
                    ctype = 'text/html; charset=utf-8'
                else:
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header('Content-Type', ctype)
                self.send_header('Cache-Control', 'no-store')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *args):
                pass

        self._server = ThreadingHTTPServer(('0.0.0.0', self._port), Handler)
        threading.Thread(target=self._server.serve_forever, daemon=True).start()
        self.get_logger().info(f'monitor on http://0.0.0.0:{self._port}/')
        self._publish_url()

    def _publish_url(self):
        urls = '\n'.join(f'http://{a}:{self._port}/' for a in ipv4_addresses())
        if urls and urls != self._urls:
            self._urls = urls
            self._pub_url.publish(String(data=urls))

    def _store(self, key, msg):
        with self._lock:
            self._data[key] = ({f: clean(getattr(msg, f)) for f in FIELDS[key]}, time.time())
            if key == 'compass' and math.isfinite(msg.true_heading_deg):
                now = time.time()
                self._compass_buf.append((now, msg.true_heading_deg, msg.field_ratio))
                while self._compass_buf and self._compass_buf[0][0] < now - 5.0:
                    self._compass_buf.popleft()

    def _on_fix(self, msg):
        with self._lock:
            self._data['fix'] = ({'lat_deg': msg.latitude, 'lon_deg': msg.longitude,
                                  'height_m': msg.altitude}, time.time())

    def _on_pose(self, msg):
        p = msg.pose.position
        with self._lock:
            self._data['pose'] = ({'e': p.x, 'n': p.y, 'u': p.z}, time.time())
            now = time.time()
            if now - self._last_track_t >= 0.5:
                self._last_track_t = now
                self._track.append((round(p.x, 3), round(p.y, 3)))
                del self._track[:-600]

    def _on_map_status(self, msg):
        try:
            st = json.loads(msg.data)
        except ValueError:
            return
        with self._lock:
            self._data['map'] = (st, time.time())

    def map_command(self, cmd):
        """Calls geo_mapper's map/start or map/stop from the HTTP thread (rclpy spins in main)."""
        cli = self._map_cli[cmd]
        if not cli.service_is_ready():
            return {'error': 'geo_mapper が動いていません'}
        done = threading.Event()
        fut = cli.call_async(Trigger.Request())
        fut.add_done_callback(lambda _: done.set())
        if not done.wait(5.0):
            return {'error': 'geo_mapper から応答がありません'}
        r = fut.result()
        return {'ok': r.success, 'message': r.message} if r.success else {'error': r.message}

    def map_track(self, start):
        """Points of the current/last recording from index `start`: [[e, n, quality, t, new_segment], ...].
        Reads only what was appended to track.csv since the last request."""
        with self._lock:
            st = self._data.get('map', ({}, 0))[0]
            path = os.path.join(st['dir'], 'track.csv') if st.get('dir') else None
            c = self._map_track
            if path != c['path']:
                c.update(path=path, offset=0, rows=[])
            if path and os.path.exists(path):
                with open(path, 'rb') as f:
                    f.seek(c['offset'])
                    chunk = f.read()
                end = chunk.rfind(b'\n') + 1          # only complete lines
                if end:
                    c['offset'] += end
                    for r in csv.reader(io.StringIO(chunk[:end].decode('utf-8'))):
                        if not r or r[0] == 'time_iso':
                            continue
                        try:
                            q = r[9] if r[9] in ('fixed', 'float') else 'other'
                            brk = len(r) > 17 and r[17] == '1'
                            c['rows'].append([float(r[6]), float(r[7]), q, float(r[1]), brk])
                        except (IndexError, ValueError):
                            pass
            start = max(0, min(start, len(c['rows'])))
            return {'dir': st.get('dir'), 'total': len(c['rows']), 'from': start,
                    'points': c['rows'][start:]}

    def mark(self, ref):
        """Heading check: the sensor X arrow points to `ref` (deg from true north) now."""
        with self._lock:
            recent = [(h, fr) for (t, h, fr) in self._compass_buf if t >= time.time() - 2.0]
            if len(recent) < 3:
                return {'error': 'no compass data in the last 2 s'}
            hs = [h for h, _ in recent]
            mean = circular_mean(hs, [1.0] * len(hs)) % 360.0
            spread = max(abs(wrap180(h - mean)) for h in hs)
            self._marks.append({'ref': ref % 360.0, 'measured': round(mean, 2),
                                'error': round(wrap180(mean - ref), 2),
                                'spread': round(spread, 2),
                                'field_ratio': round(sum(fr for _, fr in recent) / len(recent), 3),
                                'time': time.strftime('%H:%M:%S')})
            self.get_logger().info(f'heading check: ref {ref:.1f} measured {mean:.1f} '
                                   f'error {wrap180(mean - ref):+.1f}')
            return {'ok': True}

    def clear_marks(self):
        with self._lock:
            self._marks.clear()
        return {'ok': True}

    def _mark_summary(self):
        if not self._marks:
            return None
        errs = [m['error'] for m in self._marks]
        offset = circular_mean(errs, [1.0] * len(errs))
        resid = [wrap180(e - offset) for e in errs]
        comp = self._data.get('compass')
        mount = comp[0].get('mount_yaw_deg') if comp else None
        return {'offset': round(offset, 2), 'n': len(errs),
                'max_residual': round(max(abs(r) for r in resid), 2),
                'suggested_mount_yaw_deg': None if mount is None
                else round(wrap180(mount - offset), 1)}

    def snapshot(self):
        now = time.time()
        with self._lock:
            out = {k: dict(v, age_s=round(now - t, 2)) for k, (v, t) in self._data.items()}
            out['track'] = list(self._track)
            out['marks'] = list(self._marks)
            out['mark_summary'] = self._mark_summary()
        return out

    def destroy_node(self):
        self._server.shutdown()
        super().destroy_node()


PAGE = r"""<!DOCTYPE html>
<html lang="ja"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Rover monitor</title>
<style>
:root{--bg:#f6f7f9;--card:#fff;--ink:#1d2330;--mute:#6b7383;--line:#e2e5ea;--ok:#1a7f4b;--warn:#b26a00;--bad:#c0392b;--accent:#2563eb}
@media (prefers-color-scheme:dark){:root{--bg:#14171c;--card:#1d2128;--ink:#e6e9ef;--mute:#9099a8;--line:#2c323b;--ok:#3fbf7f;--warn:#e0a030;--bad:#ef6b5b;--accent:#6d9bff}}
*{box-sizing:border-box}body{margin:0;font:15px/1.45 system-ui,-apple-system,"Hiragino Sans","Noto Sans JP",sans-serif;background:var(--bg);color:var(--ink)}
header{display:flex;align-items:center;gap:12px;padding:12px 16px;border-bottom:1px solid var(--line);background:var(--card);position:sticky;top:0}
header h1{font-size:17px;margin:0;font-weight:650}#conn{font-size:13px;color:var(--mute);margin-left:auto}
main{display:grid;gap:12px;padding:12px;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));max-width:1300px;margin:auto}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:14px 16px}
.card h2{font-size:14px;margin:0 0 10px;color:var(--mute);font-weight:600;display:flex;gap:8px;align-items:center}
.age{margin-left:auto;font-weight:400;font-size:12px}
.big{font-size:30px;font-weight:650;font-variant-numeric:tabular-nums;letter-spacing:-.5px}
.badge{display:inline-block;padding:2px 10px;border-radius:99px;font-size:14px;font-weight:650;color:#fff;background:var(--mute)}
.b-fixed,.b-ok{background:var(--ok)}.b-float,.b-gnss_stale,.b-vio_only{background:var(--warn)}.b-single,.b-none,.b-bad,.b-waiting_gnss,.b-waiting_heading,.b-waiting_phone{background:var(--bad)}
table{width:100%;border-collapse:collapse;font-variant-numeric:tabular-nums}td{padding:3px 0;border-bottom:1px solid var(--line)}td:first-child{color:var(--mute);width:48%}tr:last-child td{border:0}
.stale{opacity:.4}.warn{color:var(--bad);font-weight:650}
.row{display:flex;gap:14px;align-items:center;margin-bottom:8px}
canvas{width:100%;display:block}
button{font:inherit;padding:6px 12px;border-radius:8px;border:1px solid var(--line);background:var(--bg);color:var(--ink);cursor:pointer}button:active{background:var(--line)}input{font:inherit;padding:5px 8px;border-radius:8px;border:1px solid var(--line);background:var(--card);color:var(--ink)}
</style></head><body>
<header><h1>Rover monitor</h1><span id="conn">接続中…</span></header>
<main>
<section class="card" id="c-map" style="grid-column:1/-1"><h2>GPS マッピング（軌跡・障害物・マーカー）<span class="age" id="a-map"></span></h2>
 <div class="row" style="flex-wrap:wrap;gap:8px"><span class="badge" id="m-state">-</span>
  <button id="m-start" onclick="mapCmd('start')">● 記録開始</button><button id="m-stop" onclick="mapCmd('stop')">■ 停止して保存</button>
  <span style="font-size:13px;color:var(--mute);margin-left:auto">線の色: <b style="color:#1a7f4b">FIX</b> / <b style="color:#e0a030">Float</b> / <b style="color:#c0392b">それ以外</b>　● 今の位置　■ 障害物　<b style="color:#8e44ad">◆</b> ArUco</span></div>
 <div id="m-msg" style="font-size:13px;color:var(--bad)"></div>
 <div style="display:grid;gap:12px;grid-template-columns:repeat(auto-fit,minmax(300px,1fr))">
  <canvas id="map" width="1000" height="620" style="grid-column:span 2;border:1px solid var(--line);border-radius:8px"></canvas>
  <table id="t-map"></table></div></section>
<section class="card" id="c-loc"><h2>自己位置（GPS＋コンパス）<span class="age" id="a-gc"></span></h2>
 <div class="row"><span class="badge" id="gc-state">-</span><span id="gc-src" style="color:var(--mute)"></span></div>
 <div class="row"><canvas id="dial" width="220" height="220" style="max-width:170px"></canvas>
  <div><div class="big" id="gc-heading">-</div><div style="color:var(--mute)">向き（真北から時計回り）</div></div></div>
 <table id="t-gc"></table></section>
<section class="card" id="c-gnss"><h2>GPS（ZED-F9P）<span class="age" id="a-gnss"></span></h2>
 <div class="row"><span class="badge" id="g-rtk">-</span><span class="big" id="g-hacc">-</span></div>
 <table id="t-gnss"></table></section>
<section class="card" id="c-compass"><h2>コンパス（WitMotion）<span class="age" id="a-compass"></span></h2>
 <div class="row"><span class="big" id="c-true">-</span><span id="c-dist"></span></div>
 <table id="t-compass"></table></section>
<section class="card"><h2>軌跡（ENU、最新 5 分）<span class="age" id="a-pose"></span></h2>
 <canvas id="track" width="600" height="420"></canvas>
 <table id="t-pose"></table></section>
<section class="card"><h2>コンパスの向きの確認</h2>
 <div style="color:var(--mute);font-size:14px;margin-bottom:8px">基板の <b>X の矢印</b>を下の方角に向け、2 秒ほど静止させてからボタンを押します。4 方向そろえると、ずれが一定か（取り付けや偏角）、向きで変わるか（校正）が分かります。</div>
 <div class="row" style="flex-wrap:wrap;gap:8px">
  <button onclick="mark(0)">北 0°</button><button onclick="mark(90)">東 90°</button><button onclick="mark(180)">南 180°</button><button onclick="mark(270)">西 270°</button>
  <input id="refdeg" type="number" step="0.1" placeholder="角度" style="width:80px"><button onclick="mark(+$('refdeg').value)">この角度</button>
  <button onclick="clearMarks()" style="margin-left:auto">消す</button></div>
 <div id="markmsg" style="font-size:13px;color:var(--bad)"></div>
 <table id="t-marks"></table><div id="marksum" style="margin-top:8px"></div></section>
<section class="card" id="c-phone" style="display:none"><h2>スマホ併用モード<span class="age" id="a-phone"></span></h2><table id="t-phone"></table></section>
</main>
<script>
const $=id=>document.getElementById(id);
const f=(v,d=1,u='')=>v==null||Number.isNaN(v)?'-':(typeof v==='number'?v.toFixed(d):v)+u;
function rows(id,list){$(id).innerHTML=list.map(([k,v,cls])=>`<tr><td>${k}</td><td class="${cls||''}">${v}</td></tr>`).join('')}
function age(key,o){const s=$('a-'+key);if(!o){s.textContent='データなし';return true}
 const st=o.age_s>3;s.textContent=st?`${o.age_s.toFixed(0)} 秒前（止まっている）`:`${o.age_s.toFixed(1)} 秒前`;return st}
function badge(el,v){el.textContent=v||'-';el.className='badge b-'+(v||'none')}
function dial(h,c){const cv=$('dial'),x=cv.getContext('2d'),W=cv.width,r=W/2-14,cs=getComputedStyle(document.body);
 x.clearRect(0,0,W,W);x.save();x.translate(W/2,W/2);x.strokeStyle=cs.getPropertyValue('--line');x.lineWidth=2;
 x.beginPath();x.arc(0,0,r,0,7);x.stroke();x.fillStyle=cs.getPropertyValue('--mute');x.font='600 15px system-ui';x.textAlign='center';x.textBaseline='middle';
 [['N',0],['E',90],['S',180],['W',270]].forEach(([t,a])=>{const q=a*Math.PI/180;x.fillText(t,Math.sin(q)*(r-14),-Math.cos(q)*(r-14))});
 const arrow=(a,col,w,len)=>{if(a==null)return;const q=a*Math.PI/180;x.strokeStyle=col;x.lineWidth=w;x.lineCap='round';x.beginPath();x.moveTo(0,0);x.lineTo(Math.sin(q)*len,-Math.cos(q)*len);x.stroke()};
 arrow(c,cs.getPropertyValue('--mute'),3,r-34);arrow(h,cs.getPropertyValue('--accent'),5,r-26);x.restore()}
function track(pts,cur){const cv=$('track'),x=cv.getContext('2d'),W=cv.width,H=cv.height,cs=getComputedStyle(document.body);x.clearRect(0,0,W,H);
 if(!pts.length){x.fillStyle=cs.getPropertyValue('--mute');x.font='15px system-ui';x.fillText('位置のデータがまだありません',20,30);return}
 let xs=pts.map(p=>p[0]),ys=pts.map(p=>p[1]);let cx=(Math.min(...xs)+Math.max(...xs))/2,cy=(Math.min(...ys)+Math.max(...ys))/2;
 let span=Math.max(Math.max(...xs)-Math.min(...xs),Math.max(...ys)-Math.min(...ys),2)*1.2;const s=Math.min(W,H)/span;
 const P=(e,n)=>[W/2+(e-cx)*s,H/2-(n-cy)*s];
 let step=Math.pow(10,Math.floor(Math.log10(span/2)));x.strokeStyle=cs.getPropertyValue('--mute');x.lineWidth=3;x.fillStyle=cs.getPropertyValue('--mute');x.font='24px system-ui';
 x.beginPath();x.moveTo(20,H-20);x.lineTo(20+step*s,H-20);x.stroke();x.fillText(step+' m',24,H-32);
 x.strokeStyle=cs.getPropertyValue('--accent');x.lineWidth=4;x.beginPath();pts.forEach((p,i)=>{const [a,b]=P(...p);i?x.lineTo(a,b):x.moveTo(a,b)});x.stroke();
 if(cur){const [a,b]=P(cur.e,cur.n);x.fillStyle=cs.getPropertyValue('--accent');x.beginPath();x.arc(a,b,10,0,7);x.fill()}
 x.fillStyle=cs.getPropertyValue('--mute');x.fillText('N ↑',W-60,32)}
async function tick(){let d;try{const r=await fetch('data.json',{cache:'no-store'});d=await r.json();$('conn').textContent='更新 '+new Date().toLocaleTimeString()}
 catch(e){$('conn').textContent='Pi に接続できません';return}
 await pollMap();render(d)}
async function mark(ref){if(!Number.isFinite(ref)){$('markmsg').textContent='角度を入れてください';return}
 const r=await (await fetch('mark?ref='+ref,{method:'POST'})).json();$('markmsg').textContent=r.error||''}
async function clearMarks(){await fetch('clear',{method:'POST'})}
let mapPts=[],mapDir=null,mapBusy=false;
async function pollMap(){if(mapBusy)return;mapBusy=true;
 try{const from=mapPts.length,r=await (await fetch('map.json?from='+from,{cache:'no-store'})).json();
  if(r.dir!==mapDir||r.from!==from){mapDir=r.dir;mapPts=r.from===0?r.points:[]}else mapPts=mapPts.concat(r.points)}catch(e){}
 mapBusy=false}
async function mapCmd(c){if(c==='stop'&&!confirm('記録を停止して保存しますか？'))return;$('m-msg').textContent='';
 try{const r=await (await fetch('map/'+c,{method:'POST'})).json();$('m-msg').textContent=r.error||''}catch(e){$('m-msg').textContent='Pi に接続できません'}}
function drawMap(pts,cur,obs,mks){obs=obs||[];mks=mks||[];const cv=$('map'),x=cv.getContext('2d'),W=cv.width,H=cv.height,cs=getComputedStyle(document.body);x.clearRect(0,0,W,H);
 const all=pts.map(p=>[p[0],p[1]]);if(cur)all.push(cur);obs.forEach(o=>all.push([o[0],o[1]]));mks.forEach(m=>all.push([m[1],m[2]]));
 if(!all.length){x.fillStyle=cs.getPropertyValue('--mute');x.font='26px system-ui';x.fillText('「記録開始」を押すと、ここに軌跡が描かれます',24,44);return}
 const xs=all.map(p=>p[0]),ys=all.map(p=>p[1]);const cx=(Math.min(...xs)+Math.max(...xs))/2,cy=(Math.min(...ys)+Math.max(...ys))/2;
 const sx=Math.max(...xs)-Math.min(...xs),sy=Math.max(...ys)-Math.min(...ys);const s=Math.min(W/Math.max(sx*1.15,4),H/Math.max(sy*1.15,4));
 const P=(e,n)=>[W/2+(e-cx)*s,H/2-(n-cy)*s];
 const span=Math.min(W,H)/s;const step=[1,2,5].map(k=>k*Math.pow(10,Math.floor(Math.log10(span/4)))).filter(v=>v*s<=W/4).pop()||Math.pow(10,Math.floor(Math.log10(span/4)));
 x.strokeStyle=cs.getPropertyValue('--line');x.lineWidth=1;x.beginPath();
 for(let g=Math.ceil((cx-W/2/s)/step)*step;g<cx+W/2/s;g+=step){const [a]=P(g,0);x.moveTo(a,0);x.lineTo(a,H)}
 for(let g=Math.ceil((cy-H/2/s)/step)*step;g<cy+H/2/s;g+=step){const [,b]=P(0,g);x.moveTo(0,b);x.lineTo(W,b)}x.stroke();
 const col={fixed:'#1a7f4b',float:'#e0a030',other:'#c0392b'};x.lineWidth=5;x.lineCap='round';x.lineJoin='round';
 for(let i=1;i<pts.length;i++){const p=pts[i],q=pts[i-1];if(p[4])continue;x.strokeStyle=col[p[2]];x.beginPath();x.moveTo(...P(q[0],q[1]));x.lineTo(...P(p[0],p[1]));x.stroke()}
 if(pts.length===1){x.fillStyle=col[pts[0][2]];x.beginPath();x.arc(...P(pts[0][0],pts[0][1]),5,0,7);x.fill()}
 if(pts.length){const [a,b]=P(pts[0][0],pts[0][1]);x.strokeStyle=cs.getPropertyValue('--ink');x.lineWidth=3;x.beginPath();x.arc(a,b,9,0,7);x.stroke();x.fillStyle=cs.getPropertyValue('--ink');x.font='22px system-ui';x.fillText('スタート',a+14,b-10)}
 x.font='20px system-ui';
 obs.forEach(o=>{const [a,b]=P(o[0],o[1]),r=Math.max(Math.max(o[2],o[3])*s/2,5);x.fillStyle=cs.getPropertyValue('--ink');x.globalAlpha=.75;x.fillRect(a-r,b-r,2*r,2*r);x.globalAlpha=1});
 mks.forEach(m=>{const [a,b]=P(m[1],m[2]);x.fillStyle='#8e44ad';x.beginPath();x.moveTo(a,b-12);x.lineTo(a+12,b);x.lineTo(a,b+12);x.lineTo(a-12,b);x.closePath();x.fill();x.fillText('ID '+m[0],a+15,b+6)});
 if(cur){const [a,b]=P(...cur);x.fillStyle=cs.getPropertyValue('--accent');x.strokeStyle='#fff';x.lineWidth=3;x.beginPath();x.arc(a,b,11,0,7);x.fill();x.stroke()}
 x.strokeStyle=cs.getPropertyValue('--ink');x.fillStyle=cs.getPropertyValue('--ink');x.lineWidth=4;x.lineCap='butt';x.font='24px system-ui';
 x.beginPath();x.moveTo(24,H-24);x.lineTo(24+step*s,H-24);x.stroke();x.fillText((step<1?step.toFixed(step<0.1?2:1):step)+' m',28,H-36);x.fillText('N ↑',W-66,36)}
const REJ={no_datum:'原点なし',no_localizer:'localizer なし',map_epoch_mismatch:'地図の世代違い',heading_uncertain:'方位が不確か',position_uncertain:'位置が不確か',no_transform:'変換なし',localizer_waiting_phone:'スマホ待ち',localizer_waiting_gnss:'GPS 待ち',localizer_waiting_heading:'方位待ち'};
function mapCur(g,o){if(!g||!o||g.lat_deg==null||g.age_s>3)return null;const R=6378137,r=Math.PI/180;
 return [R*Math.cos(o.lat_deg*r)*(g.lon_deg-o.lon_deg)*r,R*(g.lat_deg-o.lat_deg)*r]}
function renderMap(d){const m=d.map;age('map',m);const rec=!!(m&&m.recording);
 $('m-state').textContent=!m?'geo_mapper なし':rec?'記録中':'停止中';$('m-state').className='badge'+(rec?' b-ok':m?'':' b-bad');
 $('m-start').disabled=!m;$('m-stop').disabled=!rec;$('m-start').textContent=rec?'● 新しく記録し直す':'● 記録開始';
 drawMap(mapPts,m?mapCur(d.gnss,m.origin):null,m&&m.map_obstacles,m&&m.map_markers);if(!m||!m.dir){rows('t-map',[['保存先','~/maps/（記録を始めると作られます）']]);return}
 const c=m.counts||{},n=m.points||0,pc=v=>n?` (${(100*v/n).toFixed(0)}%)`:'';
 const dur=m.duration_s==null?'-':`${Math.floor(m.duration_s/60)} 分 ${Math.round(m.duration_s%60)} 秒`;
 rows('t-map',[['開始',(m.start||'-').replace('T',' ')],['記録時間',dur],['距離',f(m.length_m,1,' m')],['点の数',n],
  ['FIX / Float / それ以外',`${c.fixed||0}${pc(c.fixed||0)} / ${c.float||0}${pc(c.float||0)} / ${c.other||0}${pc(c.other||0)}`,n&&m.fixed_ratio<0.5?'warn':''],
  ['精度が悪く除外（> '+f(m.settings&&m.settings.max_hacc_m,1,' m')+'）',m.skipped||0],
  ...(m.objects?[['障害物（確定 / 候補）',`${m.objects.obstacles_confirmed} / ${m.objects.obstacle_clusters}`],
   ['ArUco マーカー',m.objects.markers.length?m.objects.markers.map(i=>'ID '+i).join(', '):'なし'],
   ['使わなかったスマホのデータ',Object.entries(m.objects.rejected_snapshots||{}).map(([k,v])=>`${REJ[k]||k} ${v}`).join('、')||'なし']]:[]),['保存先',m.dir.replace(/^\/home\/[^/]+/,'~')]])}
function render(d){
 renderMap(d);
 const mk=d.marks||[];
 $('t-marks').innerHTML=mk.length?'<tr><td>向けた方角</td><td>コンパス → ずれ（ゆれ）</td></tr>'+mk.map(m=>`<tr><td>${f(m.ref,1,'°')}　<span style="font-size:12px">${m.time}</span></td><td>${f(m.measured,1,'°')} → <b>${m.error>0?'+':''}${f(m.error,1,'°')}</b>（±${f(m.spread,1)}）${Math.abs(m.field_ratio-1)>0.15?' <span class="warn">磁気の乱れ</span>':''}</td></tr>`).join(''):'';
 const sm=d.mark_summary;$('marksum').innerHTML=!sm?'':`平均のずれ <b>${sm.offset>0?'+':''}${f(sm.offset,1,'°')}</b>（${sm.n} 回、平均からの最大差 ${f(sm.max_residual,1,'°')}）`+
  (sm.max_residual>10?'<br><span class="warn">方角によってずれが違います：一定のずれではなく、校正のずれか周りの磁気の影響です</span>':'')+
  (sm.suggested_mount_yaw_deg!=null?`<br>補正値の候補: mount_yaw_deg = <b>${f(sm.suggested_mount_yaw_deg,1)}</b>`:'');
 const g=d.gnss,c=d.compass,gc=d.gc,fx=d.fix,ps=d.pose;
 $('c-gnss').classList.toggle('stale',age('gnss',g));
 if(g){badge($('g-rtk'),g.rtk);$('g-hacc').textContent='±'+f(g.h_acc_m,3,' m');
  rows('t-gnss',[['衛星数',g.num_sv],['緯度',f(g.lat_deg,8)],['経度',f(g.lon_deg,8)],['標高（海面から）',f(g.h_msl_m,3,' m')],
   ['高さの精度',f(g.v_acc_m,3,' m')],['速度',f(g.ground_speed_mps,2,' m/s')],['進行方向',f(g.heading_motion_deg,1,'°')],
   ['補正データ（RTCM）',g.rtcm_age_s==null?'受信なし':f(g.rtcm_age_s,1,' 秒前'),g.rtcm_age_s==null||g.rtcm_age_s>5?'warn':''],['補正データ累計',f(g.rtcm_bytes/1024,0,' KB')]])}
 $('c-compass').classList.toggle('stale',age('compass',c));
 if(c){$('c-true').textContent=f(c.true_heading_deg,1,'°');$('c-dist').innerHTML=c.disturbed?'<span class="badge b-bad">磁気の乱れ</span>':'<span class="badge b-ok">正常</span>';
  rows('t-compass',[['磁北からの方位',f(c.magnetic_heading_deg,1,'°')],['偏角',f(c.declination_deg,1,'°')],['取り付け補正',f(c.mount_yaw_deg,1,'°')],
   ['ロール / ピッチ',f(c.roll_deg,1,'°')+' / '+f(c.pitch_deg,1,'°')],
   ['磁場の強さ（校正時=1）',f(c.field_ratio,2),Math.abs(c.field_ratio-1)>0.15?'warn':''],['伏角（校正時 43°）',f(c.dip_deg,0,'°'),Math.abs(c.dip_deg-43)>10?'warn':'']])}
 $('c-loc').classList.toggle('stale',age('gc',gc));
 if(gc){badge($('gc-state'),gc.state);$('gc-src').textContent=gc.heading_source?'向きの出どころ: '+gc.heading_source:'';
  $('gc-heading').innerHTML=gc.heading_deg==null?'-':f(gc.heading_deg,1,'°')+`<span style="font-size:16px;font-weight:500;color:var(--mute)"> ±${f(gc.heading_sigma_deg,1)}°</span>`;dial(gc.heading_deg,gc.compass_heading_deg);
  rows('t-gc',[['緯度',fx?f(fx.lat_deg,8):'-'],['経度',fx?f(fx.lon_deg,8):'-'],['位置の精度',f(gc.h_acc_m,3,' m')],['GPS の更新',f(gc.gnss_age_s,1,' 秒前')],
   ['コンパスのずれ（学習値）',gc.bias_samples?f(gc.compass_bias_deg,1,'°')+`（${gc.bias_samples} 区間）`:'まだ（RTK FIX で直進すると学習）'],
   ['走った方向（RTK）',gc.track_heading_deg==null?'-':f(gc.track_heading_deg,1,'°')+'（'+f(gc.track_age_s,0,' 秒前）')]])}
 age('pose',ps);if(ps)rows('t-pose',[['東 / 北',f(ps.e,2)+' / '+f(ps.n,2)+' m'],['高さ（原点から）',f(ps.u,2,' m')]]);
 track(d.track||[],ps);
 if(d.phone){$('c-phone').style.display='';age('phone',d.phone);const p=d.phone;
  rows('t-phone',[['状態',p.state],['方位の出どころ',p.heading_source],['θ',f(p.theta_deg,1,'°')+' ±'+f(p.theta_sigma_deg,1)],['軌跡合わせ',f(p.theta_trajectory_deg,1,'°')],
   ['WitMotion',f(p.theta_witmotion_deg,1,'°')],['スマホのコンパス',f(p.theta_phone_compass_deg,1,'°')],['位置の精度',f(p.position_sigma_m,2,' m')]])}}
const INIT=/*INIT*/null;
if(INIT)render(INIT);
setInterval(tick,500);
</script></body></html>
"""


def main(args=None):
    rclpy.init(args=args)
    node = MonitorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
