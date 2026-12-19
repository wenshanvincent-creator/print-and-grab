"""Touch-point calibration panel (R1). Reads the live file written by touch_logger.py.

    python touch_logger.py --release ...   # (separately) streams joints + URDF tip
    python calib_ui.py [--live FILE] [--port 8766]
    open http://localhost:8766

Click a corner button while the gripper tip rests on that corner of a reference
rectangle (default A4 portrait-agnostic 29.7 x 21.0 cm). The page shows the 6 distances
(4 edges + 2 diagonals) against the reference, the height spread, and PASS if all < 1 cm.
Results are saved to calib_points.json next to this file.
"""
import argparse, json, math, os, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

HERE = os.path.dirname(os.path.abspath(__file__))
ap = argparse.ArgumentParser()
ap.add_argument("--live", default="/tmp/panthera_touch.json")
ap.add_argument("--port", type=int, default=8766)
a = ap.parse_args()
OUT = os.path.join(HERE, "calib_points.json")

CORNERS = ["TL", "TR", "BL", "BR"]  # 左上 右上 左下 右下
NAMES = {"TL": "左上", "TR": "右上", "BL": "左下", "BR": "右下"}
state = {"ref": [29.7, 21.0], "points": {}}
if os.path.exists(OUT):
    try:
        state.update(json.load(open(OUT)))
    except Exception:
        pass


def live():
    try:
        d = json.load(open(a.live))
        d["age"] = time.time() - d["t"]
        return d
    except Exception as e:
        return {"error": str(e)}


def analysis():
    W, H = state["ref"]  # top/bottom edges = W, left/right edges = H
    ref = {"TL": (0, H), "TR": (W, H), "BL": (0, 0), "BR": (W, 0)}
    pts = state["points"]
    rows = []
    for x, y, kind in [("TL", "TR", "上边"), ("BL", "BR", "下边"), ("TL", "BL", "左边"),
                       ("TR", "BR", "右边"), ("TL", "BR", "对角 左上-右下"), ("TR", "BL", "对角 右上-左下")]:
        want = math.dist(ref[x], ref[y])
        if x in pts and y in pts:
            got = 100 * math.dist(pts[x]["tip"][:2], pts[y]["tip"][:2])
            rows.append({"name": kind, "want": round(want, 1), "got": round(got, 1), "err": round(got - want, 2)})
        else:
            rows.append({"name": kind, "want": round(want, 1), "got": None, "err": None})
    zs = [100 * p["tip"][2] for p in pts.values()]
    done = [r for r in rows if r["err"] is not None]
    worst = max((abs(r["err"]) for r in done), default=None)
    return {"rows": rows, "z": {k: round(100 * p["tip"][2], 1) for k, p in pts.items()},
            "z_spread": round(max(zs) - min(zs), 2) if len(zs) > 1 else None,
            "worst": None if worst is None else round(worst, 2),
            "verdict": None if len(done) < 6 else ("PASS" if worst < 1.0 else "FAIL")}


def save():
    json.dump({"ref": state["ref"], "points": state["points"], "saved": time.strftime("%Y-%m-%d %H:%M:%S")},
              open(OUT, "w"), indent=1)


PAGE = r"""<!doctype html><html lang="zh"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>R1 触点标定</title><style>
:root{--bg:#06222e;--ink:#dff1f7;--soft:#8fb3bf;--card:#0c3242;--hot:#ff2e7e;--ok:#3fd39a}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:16px/1.5 system-ui,sans-serif;padding:20px max(4vw,16px)}
h1{font-size:28px;margin:0 0 4px}.soft{color:var(--soft);font-size:14px}
.grid{display:grid;grid-template-columns:minmax(0,1fr) minmax(0,1fr);gap:20px;margin-top:16px;max-width:1100px}
@media(max-width:760px){.grid{grid-template-columns:1fr}}
.card{background:var(--card);border-radius:14px;padding:16px}
.pad{display:grid;grid-template-columns:1fr 1fr;gap:12px;aspect-ratio:1.414;padding:12px;border:2px dashed var(--soft);border-radius:8px}
.pad button{font:700 20px system-ui;border-radius:12px;border:2px solid var(--soft);background:transparent;color:var(--ink);cursor:pointer;min-height:70px}
.pad button.done{background:var(--ok);color:#06222e;border-color:var(--ok)}
.pad button:disabled{opacity:.4;cursor:not-allowed}
.pad button small{display:block;font-weight:400;font-size:12px}
.live{font-variant-numeric:tabular-nums;font-size:15px;margin-top:10px}
.dot{display:inline-block;width:12px;height:12px;border-radius:6px;margin-right:6px;vertical-align:-1px}
table{width:100%;border-collapse:collapse;font-variant-numeric:tabular-nums}td,th{padding:6px 4px;border-bottom:1px solid #1d4a5c;text-align:right}td:first-child,th:first-child{text-align:left}
.bad{color:var(--hot)}.good{color:var(--ok)}
.verdict{font-size:34px;font-weight:800;margin:6px 0}
.row{display:flex;gap:8px;flex-wrap:wrap;margin-top:12px}.row button,.row input{font:600 15px system-ui;min-height:44px;border-radius:10px;border:1.5px solid var(--soft);background:transparent;color:var(--ink);padding:0 12px}
.row input{width:6em;font-size:16px}
</style></head><body>
<h1>R1 触点标定</h1><div class="soft">把合拢的夹爪尖放到参照物的角上，停稳后点对应按钮。顺序：左上 → 右上 → 左下 → 右下。</div>
<div class="grid"><div class="card">
<div class="pad"><button id="TL">左上<small></small></button><button id="TR">右上<small></small></button><button id="BL">左下<small></small></button><button id="BR">右下<small></small></button></div>
<div class="live" id="live">读取中…</div>
<div class="row"><label class="soft" for="w">参照物 上下边(cm)</label><input id="w" inputmode="decimal"><label class="soft" for="h">左右边(cm)</label><input id="h" inputmode="decimal"><button id="setref">更新尺寸</button><button id="clear">全部清除</button></div>
</div><div class="card"><div class="verdict" id="verdict">—</div><div class="soft" id="sub"></div>
<table><thead><tr><th>段</th><th>实际 cm</th><th>算出 cm</th><th>误差 cm</th></tr></thead><tbody id="rows"></tbody></table>
<div class="soft" id="z" style="margin-top:10px"></div></div></div>
<script>
{
const $=id=>document.getElementById(id);let busy=false,last=null;
async function post(p){busy=true;try{const r=await fetch(p,{method:'POST'});render(await r.json())}finally{busy=false}}
['TL','TR','BL','BR'].forEach(c=>$(c).onclick=()=>post('/record?c='+c));
$('clear').onclick=()=>post('/clear');
$('setref').onclick=()=>post('/ref?w='+encodeURIComponent($('w').value)+'&h='+encodeURIComponent($('h').value));
function render(s){
 last=s.live;const L=s.live;
 if(L.error){$('live').textContent='没有读数：'+L.error}else{
  const fresh=L.age<1.5;$('live').innerHTML='<span class="dot" style="background:'+(!fresh?'#ff2e7e':L.still?'#3fd39a':'#f7c948')+'"></span>'+
  (!fresh?'读数已过期（记录程序没在跑）':L.still?'已静止，可以记录':'还在动…')+
  '<br>夹爪尖 x '+(L.tip[0]*100).toFixed(1)+'  y '+(L.tip[1]*100).toFixed(1)+'  z '+(L.tip[2]*100).toFixed(1)+' cm'}
 ['TL','TR','BL','BR'].forEach(c=>{const b=$(c),p=s.points[c];b.classList.toggle('done',!!p);
  b.querySelector('small').textContent=p?('('+(p.tip[0]*100).toFixed(1)+', '+(p.tip[1]*100).toFixed(1)+') 再点可覆盖'):'';
  b.disabled=!!L.error||L.age>1.5});
 if(document.activeElement!==$('w'))$('w').value=s.ref[0];if(document.activeElement!==$('h'))$('h').value=s.ref[1];
 const A=s.analysis;$('rows').innerHTML=A.rows.map(r=>'<tr><td>'+r.name+'</td><td>'+r.want+'</td><td>'+(r.got??'—')+'</td><td class="'+(r.err==null?'':Math.abs(r.err)<1?'good':'bad')+'">'+(r.err==null?'—':(r.err>0?'+':'')+r.err)+'</td></tr>').join('');
 const v=$('verdict');v.textContent=A.verdict==='PASS'?'通过':A.verdict==='FAIL'?'不通过':'已记录 '+Object.keys(s.points).length+' / 4';
 v.className='verdict '+(A.verdict==='PASS'?'good':A.verdict==='FAIL'?'bad':'');
 $('sub').textContent=A.worst==null?'':'最大误差 '+A.worst+' cm（通过线 1 cm）';
 $('z').textContent=A.z_spread==null?'':'各角高度 '+Object.entries(A.z).map(([k,z])=>({TL:'左上',TR:'右上',BL:'左下',BR:'右下'}[k])+' '+z).join(' · ')+' cm，高度差 '+A.z_spread+' cm';
}
async function poll(){if(!busy){try{render(await (await fetch('/state')).json())}catch(e){$('live').textContent='面板服务没响应'}}setTimeout(poll,300)}
poll();
}
</script></body></html>"""


class H(BaseHTTPRequestHandler):
    def log_message(self, *x):
        pass

    def send(self, obj, ctype="application/json"):
        body = obj.encode() if isinstance(obj, str) else json.dumps(obj).encode()
        self.send_response(200); self.send_header("Content-Type", ctype + "; charset=utf-8")
        self.send_header("Content-Length", str(len(body))); self.end_headers(); self.wfile.write(body)

    def full(self):
        return {"live": live(), "points": state["points"], "ref": state["ref"], "analysis": analysis()}

    def do_GET(self):
        u = urlparse(self.path)
        if u.path == "/":
            return self.send(PAGE, "text/html")
        if u.path == "/state":
            return self.send(self.full())
        self.send_error(404)

    def do_POST(self):
        u = urlparse(self.path); q = parse_qs(u.query)
        if u.path == "/record":
            c = q.get("c", [""])[0]
            d = live()
            if c in CORNERS and "error" not in d and d["age"] < 1.5:
                state["points"][c] = {"q": d["q"], "tip": d["tip"], "still": d["still"], "t": d["t"]}
                save()
                print("recorded", NAMES[c], [round(v * 100, 1) for v in d["tip"]], "still" if d["still"] else "MOVING", flush=True)
        elif u.path == "/clear":
            state["points"] = {}; save()
        elif u.path == "/ref":
            try:
                state["ref"] = [float(q["w"][0]), float(q["h"][0])]; save()
            except Exception:
                pass
        return self.send(self.full())


print(f"calibration panel on http://localhost:{a.port}  (live file {a.live})", flush=True)
ThreadingHTTPServer(("127.0.0.1", a.port), H).serve_forever()
