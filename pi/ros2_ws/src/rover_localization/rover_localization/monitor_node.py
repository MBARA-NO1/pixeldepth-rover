"""Live web monitor of GNSS, compass and localization: http://<Pi>:8080/

Python standard library only (http.server). The page polls /data.json twice a second.
Values older than 3 s are shown greyed out as stale.
"""
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rover_interfaces.msg import (CompassReading, GnssCompassStatus, GnssStatus,
                                  LocalizationStatus)
from sensor_msgs.msg import NavSatFix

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


class MonitorNode(Node):
    def __init__(self):
        super().__init__('monitor')
        self._port = self.declare_parameter('port', 8080).value
        self._lock = threading.Lock()
        self._data = {}
        self._track = []          # recent (e, n) of localization/pose
        self._last_track_t = 0.0
        subs = [(GnssStatus, 'gnss/status', 'gnss'), (CompassReading, 'compass/reading', 'compass'),
                (GnssCompassStatus, 'localization/gnss_compass_status', 'gc'),
                (LocalizationStatus, 'localization/status', 'phone')]
        for typ, topic, key in subs:
            self.create_subscription(typ, topic, lambda m, k=key: self._store(k, m), 10)
        self.create_subscription(NavSatFix, 'localization/fix', self._on_fix, 10)
        self.create_subscription(PoseStamped, 'localization/pose', self._on_pose, 10)

        node = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path.startswith('/data.json'):
                    body = json.dumps(node.snapshot()).encode()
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

    def _store(self, key, msg):
        with self._lock:
            self._data[key] = ({f: clean(getattr(msg, f)) for f in FIELDS[key]}, time.time())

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

    def snapshot(self):
        now = time.time()
        with self._lock:
            out = {k: dict(v, age_s=round(now - t, 2)) for k, (v, t) in self._data.items()}
            out['track'] = list(self._track)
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
</style></head><body>
<header><h1>Rover monitor</h1><span id="conn">接続中…</span></header>
<main>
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
 render(d)}
function render(d){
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
