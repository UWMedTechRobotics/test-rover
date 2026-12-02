#!/usr/bin/env python3
"""
Web-based car controller for Orange Pi 5 Plus + DAC.
  VA (DAC channel A) -> steering input on the controller
  VB (DAC channel B) -> throttle input on the controller

Run:   sudo python3 car_control.py
Open:  http://<orange-pi-ip>:8000   (find the IP with: hostname -I)

Controls on the page:
  - ARM button (or Enter) must be pressed before anything moves
  - Mouse / finger: drag inside the pad. Left/right = steering, up/down = throttle.
    Let go and it snaps back to neutral.
  - Keyboard: W/S = throttle forward/back, A/D = steer left/right
  - SPACE = emergency stop (disarms)
Safety: if the browser stops sending commands for WATCHDOG_S seconds
(tab closed, Wi-Fi drops, laptop sleeps) the outputs go to neutral.
"""

import json
import threading
import time
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler

# ============================ CONFIG — EDIT THIS ============================
PORT = 8000

DAC_TYPE = "MCP4728"      # "MCP4728" (I2C), "MCP4922" (SPI), or "DUMMY" (no hardware, just prints)

# I2C settings (MCP4728). List buses with: ls /dev/i2c-*   then scan: sudo i2cdetect -y <bus>
I2C_BUS = 2
I2C_ADDR = 0x60

# SPI settings (MCP4922). /dev/spidev<BUS>.<DEV>. Tie the MCP4922 LDAC pin to GND.
SPI_BUS = 0
SPI_DEV = 0

# Reference voltage = what full-scale (code 4095) outputs.
# MCP4728 here uses its INTERNAL 2.048 V reference with 2x gain -> 4.096 V full scale
# (1 mV per step, independent of supply noise). Outputs can't exceed VDD, so power the
# MCP4728 from 3.3 V or 5 V (anything >= ~3.0 V covers the 2.93 V max used below).
# If you switch to MCP4922, set this to the voltage on its VREF pin.
VREF = 4.096

STEER_CH = 0      # 0 = channel A (VA)
THROTTLE_CH = 1   # 1 = channel B (VB)

# Voltages the CONTROLLER expects. Check its datasheet and set these before arming!
# If steering turns the wrong way, swap LEFT and RIGHT.
STEER_LEFT_V = 2.90
STEER_CENTER_V = 1.66
STEER_RIGHT_V = 0.04

# If W drives it backwards, swap FWD and REV.
THROTTLE_NEUTRAL_V = 1.58  # output when stopped
THROTTLE_FWD_V = 2.93      # output at 100% forward
THROTTLE_REV_V = 0.58      # output at 100% reverse

WATCHDOG_S = 0.4           # go neutral if no command for this long
# ==========================================================================


# ------------------------------ DAC drivers -------------------------------
class DummyDAC:
    def set_code(self, ch, code):
        pass


class MCP4728:
    def __init__(self, bus, addr):
        from smbus2 import SMBus
        self.bus = SMBus(bus)
        self.addr = addr

    def set_code(self, ch, code):
        # Multi-write command for one channel: 0 1 0 0 0 DAC1 DAC0 UDAC(0 = update now)
        cmd = 0x40 | (ch << 1)
        # VREF=1 (internal 2.048 V), PD=00 (on), GAIN=1 (x2 -> 4.096 V full scale), D11..D8
        hi = 0x80 | 0x10 | ((code >> 8) & 0x0F)
        lo = code & 0xFF
        self.bus.write_i2c_block_data(self.addr, cmd, [hi, lo])


class MCP4922:
    def __init__(self, bus, dev):
        import spidev
        self.spi = spidev.SpiDev()
        self.spi.open(bus, dev)
        self.spi.max_speed_hz = 1_000_000
        self.spi.mode = 0

    def set_code(self, ch, code):
        # bit15 A/B, bit14 BUF=0, bit13 GA=1 (1x gain), bit12 SHDN=1 (active), 11..0 data
        word = (ch << 15) | (1 << 13) | (1 << 12) | (code & 0x0FFF)
        self.spi.xfer2([word >> 8, word & 0xFF])


def make_dac():
    if DAC_TYPE == "MCP4728":
        return MCP4728(I2C_BUS, I2C_ADDR)
    if DAC_TYPE == "MCP4922":
        return MCP4922(SPI_BUS, SPI_DEV)
    print("[!] DUMMY DAC mode — no hardware output, values are only printed.")
    return DummyDAC()


# ------------------------------ Control logic -----------------------------
def lerp3(x, low, mid, high):
    """x in [-1, 1] -> voltage. -1 = low, 0 = mid, +1 = high."""
    x = max(-1.0, min(1.0, x))
    return mid + x * (high - mid) if x >= 0 else mid + (-x) * (low - mid)


def volts_to_code(v):
    v = max(0.0, min(VREF, v))
    return int(round(v / VREF * 4095))


class Car:
    def __init__(self):
        self.dac = make_dac()
        self.lock = threading.Lock()
        self.last_cmd = 0.0
        self.steer = 0.0
        self.throttle = 0.0
        self.armed = False
        self.v_steer = STEER_CENTER_V
        self.v_throttle = THROTTLE_NEUTRAL_V
        self._apply(0.0, 0.0)  # start at neutral
        threading.Thread(target=self._watchdog, daemon=True).start()

    def _apply(self, steer, throttle):
        vs = lerp3(steer, STEER_LEFT_V, STEER_CENTER_V, STEER_RIGHT_V)
        vt = lerp3(throttle, THROTTLE_REV_V, THROTTLE_NEUTRAL_V, THROTTLE_FWD_V)
        self.dac.set_code(STEER_CH, volts_to_code(vs))
        self.dac.set_code(THROTTLE_CH, volts_to_code(vt))
        self.steer, self.throttle = steer, throttle
        self.v_steer, self.v_throttle = vs, vt

    def command(self, steer, throttle, armed):
        with self.lock:
            self.last_cmd = time.monotonic()
            self.armed = bool(armed)
            if not self.armed:
                steer, throttle = 0.0, 0.0
            self._apply(float(steer), float(throttle))
            return self.status()

    def neutral(self):
        with self.lock:
            self.armed = False
            self._apply(0.0, 0.0)

    def status(self):
        return {
            "armed": self.armed,
            "steer": round(self.steer, 3),
            "throttle": round(self.throttle, 3),
            "v_steer": round(self.v_steer, 3),
            "v_throttle": round(self.v_throttle, 3),
        }

    def _watchdog(self):
        tripped = False
        while True:
            time.sleep(0.05)
            stale = time.monotonic() - self.last_cmd > WATCHDOG_S
            if stale and (self.armed or self.steer or self.throttle):
                self.neutral()
                if not tripped:
                    print("[watchdog] no commands — outputs set to neutral")
                tripped = True
            elif not stale:
                tripped = False


# ------------------------------ Web page ----------------------------------
PAGE = r"""<!DOCTYPE html>
<html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
<title>Car Control</title>
<style>
  body{font-family:system-ui,sans-serif;background:#111;color:#eee;margin:0;
       display:flex;flex-direction:column;align-items:center;gap:14px;padding:16px;user-select:none}
  #pad{width:320px;height:320px;background:#222;border:2px solid #444;border-radius:12px;
       position:relative;touch-action:none;cursor:crosshair}
  #pad::before,#pad::after{content:"";position:absolute;background:#333}
  #pad::before{left:50%;top:0;bottom:0;width:1px}
  #pad::after{top:50%;left:0;right:0;height:1px}
  #dot{width:28px;height:28px;border-radius:50%;background:#4af;position:absolute;
       transform:translate(-50%,-50%);left:50%;top:50%;z-index:1}
  button{font-size:18px;padding:10px 24px;border:none;border-radius:8px;cursor:pointer}
  #arm{background:#555;color:#fff}
  #arm.on{background:#c33}
  .row{display:flex;gap:18px;align-items:center}
  .bar{width:320px;height:14px;background:#333;border-radius:7px;position:relative;overflow:hidden}
  .fill{position:absolute;top:0;bottom:0;background:#4af}
  #conn{font-size:13px}
  .ok{color:#6d6}.bad{color:#f66}
  .keys{font-size:13px;color:#999;text-align:center;line-height:1.5}
</style></head><body>
<h2 style="margin:0">Car Control</h2>
<div class="row">
  <button id="arm">ARM</button>
  <span id="conn" class="bad">connecting…</span>
</div>
<div id="pad"><div id="dot"></div></div>
<div>Steering <span id="sv">0.00</span> → <span id="vs">-</span> V</div>
<div class="bar"><div class="fill" id="sbar"></div></div>
<div>Throttle <span id="tv">0.00</span> → <span id="vt">-</span> V</div>
<div class="bar"><div class="fill" id="tbar"></div></div>
<div class="row">Max throttle
  <input type="range" id="lim" min="5" max="100" value="30"><span id="limv">30%</span>
</div>
<div class="row">Steering sensitivity
  <input type="range" id="slim" min="10" max="100" value="100"><span id="slimv">100%</span>
</div>
<div class="keys">Press <b>ARM</b> (or Enter) first.<br>
Drag in the pad, or use <b>W/S</b> throttle and <b>A/D</b> steering.<br>
<b>SPACE</b> = emergency stop.</div>

<script>
let armed=false, steer=0, throttle=0, dragging=false;
const keys={};
const pad=document.getElementById('pad'), dot=document.getElementById('dot');
const armBtn=document.getElementById('arm');
const lim=document.getElementById('lim'), slim=document.getElementById('slim');
lim.oninput=()=>document.getElementById('limv').textContent=lim.value+'%';
slim.oninput=()=>document.getElementById('slimv').textContent=slim.value+'%';

function setArmed(a){
  armed=a; armBtn.classList.toggle('on',a);
  armBtn.textContent=a?'ARMED — click to disarm':'ARM';
  if(!a){steer=0;throttle=0;}
}
armBtn.onclick=()=>{setArmed(!armed); armBtn.blur();};
function estop(){setArmed(false); dragging=false; for(const k in keys) keys[k]=false;}

// ---- mouse / touch pad ----
function padFromEvent(e){
  const r=pad.getBoundingClientRect();
  let x=(e.clientX-r.left)/r.width*2-1, y=-((e.clientY-r.top)/r.height*2-1);
  steer=Math.max(-1,Math.min(1,x)); throttle=Math.max(-1,Math.min(1,y));
}
pad.addEventListener('pointerdown',e=>{dragging=true;pad.setPointerCapture(e.pointerId);padFromEvent(e);});
pad.addEventListener('pointermove',e=>{if(dragging)padFromEvent(e);});
const release=()=>{dragging=false;steer=0;throttle=0;};
pad.addEventListener('pointerup',release);
pad.addEventListener('pointercancel',release);

// ---- keyboard ----
document.addEventListener('keydown',e=>{
  const k=e.key.toLowerCase();
  if(k===' '){estop();e.preventDefault();return;}
  if(k==='enter'){setArmed(true);return;}
  keys[k]=true;
});
document.addEventListener('keyup',e=>{keys[e.key.toLowerCase()]=false;});
window.addEventListener('blur',estop);   // tab loses focus -> stop
document.addEventListener('visibilitychange',()=>{if(document.hidden)estop();});

// smooth ramping for keyboard control
const RAMP_T=1.5, RAMP_S=3.0, RETURN=4.0, DT=0.05;
function approach(v,target,rate){const d=target-v,s=rate*DT;return Math.abs(d)<=s?target:v+Math.sign(d)*s;}
function keyboardStep(){
  if(dragging) return;
  const tT=(keys['w']?1:0)-(keys['s']?1:0);
  const tS=(keys['d']?1:0)-(keys['a']?1:0);
  throttle=approach(throttle,tT,tT===0?RETURN:RAMP_T);
  steer=approach(steer,tS,tS===0?RETURN:RAMP_S);
}

// ---- send loop ----
let inflight=false, fails=0;
async function tick(){
  keyboardStep();
  const outS=armed?steer*slim.value/100:0;
  const outT=armed?throttle*lim.value/100:0;
  // draw dot at the raw input position
  dot.style.left=((steer+1)/2*100)+'%';
  dot.style.top=((1-(throttle+1)/2)*100)+'%';
  dot.style.background=armed?'#4af':'#666';
  if(inflight) return;
  inflight=true;
  try{
    const r=await fetch('/cmd',{method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({steer:outS,throttle:outT,armed:armed})});
    const s=await r.json(); fails=0;
    document.getElementById('conn').textContent='connected'; document.getElementById('conn').className='ok';
    document.getElementById('sv').textContent=s.steer.toFixed(2);
    document.getElementById('tv').textContent=s.throttle.toFixed(2);
    document.getElementById('vs').textContent=s.v_steer.toFixed(2);
    document.getElementById('vt').textContent=s.v_throttle.toFixed(2);
    bar('sbar',s.steer); bar('tbar',s.throttle);
    if(!s.armed && armed) setArmed(false);   // server tripped the watchdog
  }catch(e){
    if(++fails>3){document.getElementById('conn').textContent='DISCONNECTED';
      document.getElementById('conn').className='bad'; setArmed(false);}
  }finally{inflight=false;}
}
function bar(id,v){
  const el=document.getElementById(id);
  if(v>=0){el.style.left='50%';el.style.width=(v*50)+'%';}
  else{el.style.left=(50+v*50)+'%';el.style.width=(-v*50)+'%';}
}
setInterval(tick,DT*1000);
</script></body></html>"""


# ------------------------------ HTTP server -------------------------------
car = None


class Handler(BaseHTTPRequestHandler):
    def _send(self, code, body, ctype):
        data = body.encode() if isinstance(body, str) else body
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            self._send(200, PAGE, "text/html; charset=utf-8")
        elif self.path == "/status":
            self._send(200, json.dumps(car.status()), "application/json")
        else:
            self._send(404, "not found", "text/plain")

    def do_POST(self):
        if self.path != "/cmd":
            return self._send(404, "not found", "text/plain")
        try:
            n = int(self.headers.get("Content-Length", 0))
            msg = json.loads(self.rfile.read(n) or b"{}")
            st = car.command(msg.get("steer", 0), msg.get("throttle", 0), msg.get("armed", False))
            self._send(200, json.dumps(st), "application/json")
        except Exception as e:
            car.neutral()
            self._send(400, json.dumps({"error": str(e)}), "application/json")

    def log_message(self, *args):
        pass  # keep the terminal quiet (commands arrive 20x per second)


def main():
    global car
    car = Car()
    server = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    print(f"Car control running on http://0.0.0.0:{PORT}  (DAC: {DAC_TYPE})")
    print("Open http://<this-pi's-ip>:%d in a browser. Ctrl+C to quit." % PORT)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        car.neutral()
        print("\nOutputs set to neutral. Bye.")


if __name__ == "__main__":
    main()
