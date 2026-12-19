"""Local web panel to open/close the Panthera gripper (motor 7) in small steps.

    .venv/bin/python -u edge/panthera/gripper_ui.py [--port 8765]
    then open http://localhost:8765

Only motor 7 is in the robot config, so nothing else can move. All SDK calls run in one
control thread at 50 Hz; HTTP handlers only change shared state.
- Starts LIMP (nothing commanded). The first step press switches to HOLD at current pos + step.
- Torque cap = squeeze-force limit. When the jaws close on something, the reported torque rises
  to the cap and the position stops changing: that means it's gripping.
- "Release" = go limp. Whatever the gripper holds may fall out.
"""
import argparse, json, os, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import hightorque_robot as h

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=8765)
args = ap.parse_args()

HERE = os.path.dirname(os.path.abspath(__file__))
robot = h.Robot(os.path.join(HERE, "gripper.yaml"))
motor = robot.get_motors()[0]
assert motor.get_motor_id() == 7

lock = threading.Lock()
st = {"mode": "limp", "target": None, "tmax": 0.5, "vel": 0.5,
      "pos": None, "vel_now": 0.0, "torque": 0.0, "fault": 0, "mmode": 0, "err": ""}


def control_loop():
    while True:
        t = time.time()
        try:
            robot.send_get_motor_state_cmd()
            time.sleep(0.004)
            s = motor.get_current_motor_state()
            with lock:
                st.update(pos=float(s.position), vel_now=float(s.velocity), torque=float(s.torque),
                          fault=int(s.fault), mmode=int(s.mode))
                if abs(st["pos"]) > 50:
                    st["err"] = "gripper not responding (power / CAN channel?)"
                if st["fault"]:
                    st["mode"], st["err"] = "limp", f"fault {st['fault']}: released"
                mode, target, tmax, vel = st["mode"], st["target"], st["tmax"], st["vel"]
            if mode == "hold" and target is not None:
                motor.pos_vel_MAXtqe(target, vel, tmax)
                robot.motor_send_cmd()
            elif mode == "limp_now":
                for _ in range(2):
                    motor.stop(); robot.motor_send_cmd(); time.sleep(0.02)
                with lock:
                    st["mode"] = "limp"
        except Exception as e:  # keep the loop alive, show the error
            with lock:
                st["err"] = repr(e)
        time.sleep(max(0.0, 0.02 - (time.time() - t)))


def handle_cmd(c):
    with lock:
        a = c.get("action")
        if a == "step":
            base = st["target"] if st["mode"] == "hold" and st["target"] is not None else st["pos"]
            if base is None or abs(base) > 50:
                return "no valid position yet"
            st["target"] = base + float(c["delta"])
            st["mode"] = "hold"
        elif a == "hold_here":
            st["target"], st["mode"] = st["pos"], "hold"
        elif a == "release":
            st["mode"], st["target"] = "limp_now", None
        elif a == "tmax":
            st["tmax"] = max(0.1, min(2.0, float(c["value"])))
        elif a == "clear":
            st["err"] = ""
        return "ok"


PAGE = """<!doctype html><html lang="zh"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>夹爪控制</title>
<style>
:root{--bg:#f6f7f9;--card:#fff;--fg:#16181d;--mute:#667085;--acc:#2563eb;--warn:#d92d20;--ok:#079455;--line:#e4e7ec}
@media (prefers-color-scheme:dark){:root{--bg:#0f1115;--card:#181b21;--fg:#e6e8ec;--mute:#98a2b3;--acc:#5b8def;--warn:#f97066;--ok:#47cd89;--line:#2a2f37}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--fg);font:15px/1.5 -apple-system,system-ui,sans-serif}
main{max-width:560px;margin:0 auto;padding:20px 16px}h1{font-size:20px;margin:0 0 4px}.sub{color:var(--mute);margin:0 0 16px}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:16px;margin-bottom:12px}
.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}.k{color:var(--mute);font-size:12px}.v{font:600 22px/1.2 ui-monospace,monospace}
.row{display:flex;gap:8px;flex-wrap:wrap}button{flex:1;min-width:90px;padding:12px;border-radius:10px;border:1px solid var(--line);
background:var(--card);color:var(--fg);font-size:15px;cursor:pointer}button:active{transform:scale(.98)}
.pri{background:var(--acc);color:#fff;border-color:var(--acc)}.dan{color:var(--warn);border-color:var(--warn)}
.pill{display:inline-block;padding:2px 10px;border-radius:99px;font-size:13px;border:1px solid var(--line)}
.hold{color:var(--acc);border-color:var(--acc)}.grip{color:var(--ok);border-color:var(--ok)}.err{color:var(--warn);min-height:1.5em}
input[type=range]{width:100%}.bar{height:8px;border-radius:4px;background:var(--line);overflow:hidden}.bar>i{display:block;height:100%;background:var(--acc)}
</style></head><body><main>
<h1>夹爪控制 · Gripper (J7)</h1><p class="sub">一点点开合夹住松果 CAM。只有夹爪这个电机会动。</p>
<div class="card"><div class="row" style="justify-content:space-between;align-items:center">
<span>状态 <span id="mode" class="pill">—</span></span><span id="gripping" class="pill" style="display:none">已夹紧</span></div>
<div class="grid" style="margin-top:12px"><div><div class="k">位置 rad</div><div class="v" id="pos">—</div></div>
<div><div class="k">目标 rad</div><div class="v" id="tgt">—</div></div><div><div class="k">夹持力 (力矩)</div><div class="v" id="tq">—</div></div></div>
<div style="margin-top:10px"><div class="k">夹持力 / 上限</div><div class="bar"><i id="tqbar" style="width:0"></i></div></div></div>
<div class="card"><div class="k" style="margin-bottom:8px">步进（不知道哪边是“合”：先点小步，看夹爪往哪动）</div>
<div class="row"><button onclick="step(-0.1)">− 0.1</button><button onclick="step(-0.03)">− 0.03</button>
<button onclick="step(0.03)">+ 0.03</button><button onclick="step(0.1)">+ 0.1</button></div></div>
<div class="card"><div class="k">力矩上限（夹紧力上限）：<b id="tmv">0.5</b></div>
<input id="tm" type="range" min="0.1" max="1.5" step="0.1" value="0.5" oninput="tmv.textContent=this.value" onchange="cmd({action:'tmax',value:this.value})">
<div class="k">夹住后力矩会升到上限、位置不再变 = 夹紧了。先用小的，夹不稳再加。</div></div>
<div class="card row"><button class="pri" onclick="cmd({action:'hold_here'})">保持当前位置</button>
<button class="dan" onclick="if(confirm('放松后夹爪会松开，松果可能掉下来，确定？'))cmd({action:'release'})">放松（会松开）</button></div>
<div class="err" id="err"></div>
<p class="sub" style="font-size:13px">键盘：← / → 小步，Shift + ← / → 大步，空格 = 保持</p>
</main><script>
const $=id=>document.getElementById(id);let tmax=0.5;
async function cmd(c){const r=await fetch('/cmd',{method:'POST',body:JSON.stringify(c)});const t=await r.text();if(t!=='ok')$('err').textContent=t}
function step(d){cmd({action:'step',delta:d})}
document.addEventListener('keydown',e=>{if(e.key==='ArrowRight')step(e.shiftKey?0.1:0.03);if(e.key==='ArrowLeft')step(e.shiftKey?-0.1:-0.03);if(e.key===' '){e.preventDefault();cmd({action:'hold_here'})}});
async function poll(){try{const s=await (await fetch('/state')).json();tmax=s.tmax;
$('pos').textContent=s.pos==null?'—':s.pos.toFixed(3);$('tgt').textContent=s.target==null?'—':s.target.toFixed(3);
$('tq').textContent=s.torque.toFixed(2);$('tqbar').style.width=Math.min(100,Math.abs(s.torque)/s.tmax*100)+'%';
const m=$('mode');m.textContent=s.mode==='hold'?'保持中':'放松';m.className='pill '+(s.mode==='hold'?'hold':'');
const g=s.mode==='hold'&&Math.abs(s.torque)>0.8*s.tmax&&Math.abs(s.vel_now)<0.05;const gp=$('gripping');gp.style.display=g?'inline-block':'none';gp.className='pill grip';
$('err').textContent=s.err||''}catch(e){$('err').textContent='连接不上控制程序'}setTimeout(poll,150)}poll();
</script></body></html>"""


class H(BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def _send(self, code, body, ctype):
        b = body.encode()
        self.send_response(code); self.send_header("Content-Type", ctype); self.send_header("Content-Length", str(len(b)))
        self.end_headers(); self.wfile.write(b)
    def do_GET(self):
        if self.path == "/state":
            with lock:
                self._send(200, json.dumps(st), "application/json")
        else:
            self._send(200, PAGE, "text/html; charset=utf-8")
    def do_POST(self):
        n = int(self.headers.get("Content-Length", 0))
        self._send(200, handle_cmd(json.loads(self.rfile.read(n) or b"{}")), "text/plain; charset=utf-8")


threading.Thread(target=control_loop, daemon=True).start()
print(f"gripper UI on http://localhost:{args.port}", flush=True)
try:
    ThreadingHTTPServer(("127.0.0.1", args.port), H).serve_forever()
except KeyboardInterrupt:
    pass
finally:
    # Exiting sends nothing: with motor_timeout_ms 0 the motor keeps its last command,
    # so a gripped camera stays gripped. Use the Release button to go limp.
    os._exit(0)
