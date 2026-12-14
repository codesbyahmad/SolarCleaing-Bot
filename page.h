#pragma once
/* Web page for the SC Remote (v3.0 Precision Autopilot + Teach & Repeat + Manual Hazard Guard). */
const char PAGE[] PROGMEM = R"HTML(
<!doctype html>
<html lang="en"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<meta name="theme-color" content="#05070a">
<title>SC Remote v3.0</title>
<style>
:root{
  --txt:#e6eef9; --mut:#7f8ea6; --line:#1c2533;
  --ac:#2dd4bf; --ac2:#38bdf8; --ok:#34d399; --warn:#fbbf24; --bad:#f87171;
}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
html,body{height:100%}
body{
  margin:0;background:#05070a;color:var(--txt);
  font-family:system-ui,-apple-system,"Segoe UI",Roboto,Arial,sans-serif;
  user-select:none;-webkit-user-select:none;overscroll-behavior:none;
  background-image:radial-gradient(900px 520px at 50% -12%,#0e2c40 0,#05070a 62%);
  background-repeat:no-repeat;background-attachment:fixed;
}

.app{display:flex;gap:12px;padding:12px;height:100dvh}
.hud{flex:0 0 clamp(248px,30vw,346px);display:flex;flex-direction:column;gap:8px;overflow:auto;scrollbar-width:none}
.hud::-webkit-scrollbar{display:none}
.hud>*{flex:0 0 auto}
.padwrap{flex:1 1 auto;min-width:0;min-height:0;display:grid;place-items:center}
@media (orientation:portrait){
  .app{flex-direction:column;height:auto;min-height:100dvh}
  .padwrap{height:min(54vh,460px);flex:0 0 auto;width:100%}
  .hud{flex:0 0 auto;overflow:visible;width:100%}
}

.card{background:linear-gradient(180deg,#111823,#0a0e14);border:1px solid var(--line);border-radius:16px}
.head{display:flex;align-items:center;gap:10px;padding:10px 12px}
.logo{width:38px;height:38px;flex:0 0 auto;border-radius:12px;display:grid;place-items:center;font-weight:900;font-size:13px;
  letter-spacing:.5px;color:#04141a;background:linear-gradient(135deg,var(--ac),var(--ac2));box-shadow:0 0 18px #2dd4bf55}
.head b{display:block;font-size:11.5px;letter-spacing:.15em}
.head span{display:block;font-size:9px;letter-spacing:.18em;color:var(--mut);margin-top:2px}
.link{margin-left:auto;display:flex;align-items:center;gap:6px;font-size:9px;letter-spacing:.16em;color:var(--mut);font-weight:700}
.dot{width:9px;height:9px;border-radius:50%;background:var(--bad);color:var(--bad);box-shadow:0 0 10px currentColor;transition:.2s}
.dot.on{background:var(--ok);color:var(--ok)}

.chips{display:flex;gap:6px}
.chip{flex:1;text-align:center;font-size:9.5px;letter-spacing:.12em;font-weight:800;padding:9px 5px;border-radius:12px;
  background:#0a0f16;border:1px solid var(--line);color:var(--mut);transition:.2s;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.chip.live{color:var(--ac);border-color:#134e4a;background:linear-gradient(180deg,#0b2b28,#08171a);box-shadow:0 0 16px #2dd4bf22}
.chip.warn{color:var(--warn);border-color:#78350f;background:#1c1307}
.chip.bad{color:var(--bad);border-color:#4c1d1d;background:#1a0b0b}

.errbox{display:none;font-size:9.5px;font-weight:700;letter-spacing:.08em;color:#fecaca;background:#260d0d;
  border:1px solid #7f1d1d;border-radius:11px;padding:7px 10px;text-align:center}
.errbox.show{display:block}
.ovbar{display:none;gap:6px}
.ovbar.show{display:flex}
.ovbtn{flex:1;padding:8px 6px;border-radius:11px;font-size:9.5px;font-weight:800;letter-spacing:.12em;text-align:center;cursor:pointer;border:1px solid var(--line)}
.ovbtn.res{color:#052e16;background:linear-gradient(135deg,#34d399,#2dd4bf);border-color:#0f766e}
.ovbtn.abrt{color:#fecaca;background:#260d0d;border-color:#7f1d1d}

.teach{padding:9px 11px;display:flex;flex-direction:column;gap:6px}
.thdr{display:flex;justify-content:space-between;align-items:center;font-size:8.8px;font-weight:800;letter-spacing:.13em;color:var(--mut)}
.tpill{padding:2px 7px;border-radius:99px;font-size:8.2px;font-weight:800;letter-spacing:.09em;border:1px solid var(--line);background:#090e15;color:var(--mut)}
.tpill.ok{color:var(--ok);border-color:#0f766e;background:#07231e}
.tpill.rec{color:#fecaca;border-color:#dc2626;background:#350d0d;box-shadow:0 0 12px #ef444444}
.tpill.warn{color:var(--warn);border-color:#854d0e;background:#241706}
.tbtns{display:flex;gap:5px}
.tcbtn{flex:1;padding:7px 4px;border-radius:10px;font-size:8.8px;font-weight:800;letter-spacing:.09em;text-align:center;cursor:pointer;border:1px solid var(--line);background:#0c131d;color:var(--txt);transition:.15s}
.tcbtn:active{filter:brightness(1.28)}
.tcbtn.rec{color:#fca5a5;border-color:#7f1d1d;background:#1d0b0d}
.tcbtn.rec.live{color:#fff;background:linear-gradient(135deg,#dc2626,#b91c1c);border-color:#ef4444}
.tcbtn.play{color:#042419;background:linear-gradient(135deg,#2dd4bf,#38bdf8);border-color:#0d9488}
.tcbtn.loop{flex:0 0 auto;padding:7px 7px;color:var(--mut)}
.tcbtn.loop.on{color:var(--ac);border-color:#115e59;background:#082623}
.tcbtn.clr{flex:0 0 auto;padding:7px 8px;color:var(--mut)}

.gauges{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.gauge{padding:8px 8px 6px;border-radius:14px;background:linear-gradient(180deg,#111823,#0a0e14);border:1px solid var(--line);text-align:center}
.gauge svg{width:100%;display:block;overflow:visible}
.gauge .gl{font-size:8.5px;letter-spacing:.2em;color:var(--mut);font-weight:700;margin-top:-2px}
.gauge .fill{transition:stroke-dashoffset .25s ease}

.dist{padding:11px 12px 12px}
.drow{display:flex;justify-content:space-between;align-items:baseline;font-size:9.5px;letter-spacing:.14em;color:var(--mut);font-weight:700;margin-bottom:4px}
.drow b{color:var(--txt);font-size:12px;letter-spacing:0;font-weight:800}
.dmeta{font-size:8.5px;color:#5c708a;letter-spacing:.08em;margin:-6px 0 9px;display:flex;justify-content:space-between}
.bar{height:6px;border-radius:4px;background:#151d28;overflow:hidden;margin-bottom:10px;box-shadow:inset 0 1px 2px #000}
.bar:last-child{margin-bottom:0}
.bar i{display:block;height:100%;width:0;border-radius:4px;background:linear-gradient(90deg,var(--ac),var(--ac2));transition:width .2s,background .2s}
.bar i.warn{background:linear-gradient(90deg,#f59e0b,#fbbf24)}
.bar i.bad{background:linear-gradient(90deg,#ef4444,#f87171)}

.tune{padding:10px 12px;display:none;flex-direction:column;gap:7px}
.tune.show{display:flex}
.trow{display:flex;align-items:center;justify-content:space-between;gap:8px;font-size:9.5px;font-weight:700;color:var(--mut);letter-spacing:.1em}
.trow input{flex:1;accent-color:var(--ac)}
.trow b{width:46px;text-align:right;color:var(--txt);font-size:10.5px;letter-spacing:0}
.tbtn{background:#0e1722;border:1px solid var(--line);color:var(--ac);border-radius:9px;padding:6px;font-size:9px;
  font-weight:800;letter-spacing:.14em;cursor:pointer;text-align:center}
.tbtn:active{filter:brightness(1.3)}
.tpre{display:flex;gap:6px}
.tpre .tbtn{flex:1;color:var(--ac2);padding:5px 4px;font-size:8.5px;letter-spacing:.08em}

.hint{font-size:8.8px;color:#52637a;text-align:center;letter-spacing:.07em;line-height:1.55;padding:0 4px 6px}

.pad{position:relative;--u:.4px;width:600px;height:400px;filter:drop-shadow(0 24px 40px #0008)}
.shell{position:absolute;inset:0;width:100%;height:100%;display:block}

.pad .ctl{position:absolute;transform:translate(-50%,-50%);touch-action:none;cursor:pointer}

.trig,.bump{display:grid;place-items:center;font-weight:800;letter-spacing:.1em;
  color:#7e8fa6;border:1px solid rgba(255,255,255,.08);
  box-shadow:0 5px 12px #000a,inset 0 2px 2px rgba(255,255,255,.10),inset 0 -3px 6px rgba(0,0,0,.55);
  transition:filter .08s,color .08s,box-shadow .08s}
.trig{font-size:calc(var(--u)*46);border-radius:calc(var(--u)*26);background:linear-gradient(180deg,#222b38,#0e131a)}
.bump{font-size:calc(var(--u)*50);border-radius:calc(var(--u)*46) calc(var(--u)*46) calc(var(--u)*16) calc(var(--u)*16);
  background:linear-gradient(180deg,#2c3646,#141a23)}
.trig.act,.bump.act{filter:brightness(1.45);color:var(--ac);box-shadow:0 0 22px #2dd4bf66,inset 0 0 12px #2dd4bf33}

.cbtn{display:grid;place-items:center;border-radius:50%;color:#8ea0b8;
  background:radial-gradient(circle at 38% 30%,#39445a,#161d27 72%,#0b0f16);
  box-shadow:0 4px 9px #000a,inset 0 2px 2px rgba(255,255,255,.16),inset 0 -3px 5px rgba(0,0,0,.6);
  transition:filter .08s,color .08s}
.cbtn.act{filter:brightness(1.5);color:var(--ac)}
.cbtn svg{width:56%;height:56%;display:block}

.fbtn{display:grid;place-items:center;border-radius:50%;font-weight:900;color:#07110c;
  width:9%;aspect-ratio:1;font-size:calc(var(--u)*62);line-height:1;
  box-shadow:0 5px 12px #000a,inset 0 -4px 7px rgba(0,0,0,.35),inset 0 3px 4px rgba(255,255,255,.45);
  transition:transform .07s,filter .07s}
.fbtn.act{transform:translate(-50%,-50%) scale(.9);filter:brightness(1.35)}
.fbtn.a{background:radial-gradient(circle at 36% 28%,#86efac,#22c55e 55%,#15803d)}
.fbtn.b{background:radial-gradient(circle at 36% 28%,#fca5a5,#ef4444 55%,#b91c1c);color:#1a0707}
.fbtn.x{background:radial-gradient(circle at 36% 28%,#93c5fd,#3b82f6 55%,#1d4ed8);color:#05101f}
.fbtn.y{background:radial-gradient(circle at 36% 28%,#fde68a,#f59e0b 55%,#b45309);color:#1a1204}
.fbtn.glow{box-shadow:0 0 0 2px #2dd4bf,0 0 22px #2dd4bfaa,inset 0 -4px 7px rgba(0,0,0,.35)}

.dpad i{position:absolute;display:block;pointer-events:none;
  background:linear-gradient(180deg,#3b4759,#1a212c);
  box-shadow:0 3px 8px #000a,inset 0 2px 2px rgba(255,255,255,.16),inset 0 -3px 5px rgba(0,0,0,.55)}
.dpad .dh{left:0;top:33.4%;width:100%;height:33.2%;border-radius:calc(var(--u)*26)}
.dpad .dv{left:33.4%;top:0;width:33.2%;height:100%;border-radius:calc(var(--u)*26)}
.dpad .dc{left:37%;top:37%;width:26%;height:26%;border-radius:50%;
  background:radial-gradient(circle at 40% 32%,#4c596e,#121821)}
.dkey{position:absolute;width:33.4%;height:33.4%;border-radius:calc(var(--u)*18);background:transparent;transition:background .06s}
.dkey.up{left:33.3%;top:0}
.dkey.dn{left:33.3%;top:66.6%}
.dkey.lf{left:0;top:33.3%}
.dkey.rt{left:66.6%;top:33.3%}
.dkey.act{background:radial-gradient(circle,#2dd4bf88,#2dd4bf00 78%)}

.stick{width:22%;aspect-ratio:1;border-radius:50%;touch-action:none;
  background:radial-gradient(circle at 50% 42%,#080b10 0%,#080b10 54%,#18202c 74%,#2b3644 89%,#10161e 100%);
  box-shadow:inset 0 7px 16px #000e,inset 0 -3px 8px rgba(255,255,255,.05),0 0 0 2px rgba(255,255,255,.045),0 8px 20px #000a}
.stick::after{content:'';position:absolute;inset:9%;border-radius:50%;border:2px solid rgba(255,255,255,.05);
  box-shadow:inset 0 0 14px #000c;pointer-events:none}
.stick.act{box-shadow:inset 0 7px 16px #000e,inset 0 -3px 8px rgba(255,255,255,.05),0 0 0 2px rgba(45,212,191,.45),0 0 22px #2dd4bf55,0 8px 20px #000a}
.knob{position:absolute;left:50%;top:50%;width:50%;aspect-ratio:1;margin:-25% 0 0 -25%;border-radius:50%;
  background:radial-gradient(circle at 36% 30%,#59647a 0%,#333d4d 32%,#1b222c 66%,#0b0f15 100%);
  box-shadow:0 7px 14px #000c,0 2px 3px #000a,inset 0 3px 4px rgba(255,255,255,.20),inset 0 -4px 8px rgba(0,0,0,.75);
  will-change:transform;pointer-events:none}
.knob::after{content:'';position:absolute;inset:26%;border-radius:50%;border:2px solid rgba(45,212,191,.25)}
</style>
</head><body>

<div class="app">

  <aside class="hud">

    <div class="card head">
      <div class="logo">SC</div>
      <div><b>SOLAR CLEANER</b><span>PRECISION CONSOLE v3.0</span></div>
      <div class="link"><i class="dot" id="dot"></i><span id="linkTxt">OFFLINE</span></div>
    </div>

    <div class="chips">
      <div class="chip" id="chipMode">MANUAL</div>
      <div class="chip" id="chipRoller">ROLLER OFF</div>
    </div>

    <div class="errbox" id="errBox"></div>

    <div class="ovbar" id="ovBar">
      <div class="ovbtn res" id="btnResume">RESUME</div>
      <div class="ovbtn abrt" id="btnAbort">ABORT (/STOP)</div>
    </div>

    <div class="card teach">
      <div class="thdr">
        <span>TEACH &amp; REPEAT</span>
        <span class="tpill" id="pillGuard">GUARD: STANDBY</span>
        <span class="tpill" id="pillQueue">0 SEGS</span>
      </div>
      <div class="tbtns">
        <div class="tcbtn rec" id="btnRec">● REC PATH</div>
        <div class="tcbtn play" id="btnPlay">▶ REPLAY</div>
        <div class="tcbtn loop" id="btnLoop" title="Loop Replay">↻</div>
        <div class="tcbtn clr" id="btnClr" title="Clear Saved Path">✕</div>
      </div>
    </div>

    <div class="gauges">
      <div class="gauge">
        <svg viewBox="0 0 120 74">
          <defs><linearGradient id="gd1" x1="0" y1="0" x2="1" y2="0">
            <stop offset="0" stop-color="#2dd4bf"/><stop offset="1" stop-color="#38bdf8"/></linearGradient></defs>
          <path d="M12,62 A48,48 0 0,1 108,62" fill="none" stroke="#18212d" stroke-width="9" stroke-linecap="round"/>
          <path id="gDrive" class="fill" d="M12,62 A48,48 0 0,1 108,62" fill="none" stroke="url(#gd1)" stroke-width="9"
                stroke-linecap="round" stroke-dasharray="150.8" stroke-dashoffset="150.8"/>
          <text id="vDrive" x="60" y="56" text-anchor="middle" font-size="21" font-weight="800" fill="#e6eef9"
                font-family="system-ui,sans-serif">--</text>
        </svg>
        <div class="gl">DRIVE</div>
      </div>
      <div class="gauge">
        <svg viewBox="0 0 120 74">
          <defs><linearGradient id="gd2" x1="0" y1="0" x2="1" y2="0">
            <stop offset="0" stop-color="#38bdf8"/><stop offset="1" stop-color="#a78bfa"/></linearGradient></defs>
          <path d="M12,62 A48,48 0 0,1 108,62" fill="none" stroke="#18212d" stroke-width="9" stroke-linecap="round"/>
          <path id="gRoll" class="fill" d="M12,62 A48,48 0 0,1 108,62" fill="none" stroke="url(#gd2)" stroke-width="9"
                stroke-linecap="round" stroke-dasharray="150.8" stroke-dashoffset="150.8"/>
          <text id="vRoll" x="60" y="56" text-anchor="middle" font-size="21" font-weight="800" fill="#e6eef9"
                font-family="system-ui,sans-serif">--</text>
        </svg>
        <div class="gl">ROLLER</div>
      </div>
    </div>

    <div class="card dist">
      <div class="drow"><span>FRONT SENSOR</span><b id="vFront">--</b></div>
      <div class="bar"><i id="bFront"></i></div>
      <div class="dmeta"><span id="mBase">BASE: --</span><span id="mThresh">EDGE ≥-- · OBS ≤--</span></div>
      <div class="drow"><span>LEFT SENSOR</span><b id="vLeft">--</b></div>
      <div class="bar"><i id="bLeft"></i></div>
      <div class="dmeta" style="margin-bottom:0"><span id="mLeftMode">MODE: AUTO</span><span id="mToggleTune" style="color:#2dd4bf;cursor:pointer">TUNE AUTO ▾</span></div>
    </div>

    <div class="card tune" id="tuneCard">
      <div class="tpre">
        <div class="tbtn" id="preTopcon">610W TOPCON (9L)</div>
        <div class="tbtn" id="preBench">BENCH DEMO (4L)</div>
      </div>
      <div class="trow"><span>AUTO SPD</span><input id="slSpd" type="range" min="25" max="80" step="1" value="55"><b id="lbSpd">55%</b></div>
      <div class="trow"><span>TURN SPD</span><input id="slTspd" type="range" min="45" max="90" step="1" value="72"><b id="lbTspd">72%</b></div>
      <div class="trow"><span>90° TURN</span><input id="slTurn" type="range" min="250" max="1500" step="5" value="830"><b id="lbTurn">830ms</b></div>
      <div class="trow"><span>LANE SHIFT</span><input id="slShift" type="range" min="250" max="1800" step="20" value="800"><b id="lbShift">800ms</b></div>
      <div class="trow"><span>MAX LANE</span><input id="slFwd" type="range" min="4000" max="30000" step="500" value="22000"><b id="lbFwd">22.0s</b></div>
      <div class="trow"><span>LANES</span><input id="slLanes" type="range" min="1" max="16" step="1" value="9"><b id="lbLanes">9</b></div>
      <div class="tbtn" id="btnSaveTune">APPLY AUTOPILOT TUNING</div>
    </div>

    <div class="hint">L-STICK / WASD DRIVE (SAFE GUARD + OVERRIDE) · R-STICK / RT ROLLER<br>A ROLLER · B/RB/SPACE STOP · LB/G AUTO · T REC · P REPLAY · X/Y TEST<br><span style="color:#5a6a80">v3.0 = S-Curve 20ms · Manual Auto-Retreat · Teach &amp; Repeat NVS Queue</span></div>
  </aside>

  <main class="padwrap" id="padwrap">
    <div class="pad" id="pad">

      <svg class="shell" viewBox="0 0 1500 1000" aria-hidden="true">
        <defs>
          <linearGradient id="gBody" x1="0" y1="0" x2="0" y2="1">
            <stop offset="0%"   stop-color="#3a4555"/>
            <stop offset="17%"  stop-color="#262e3b"/>
            <stop offset="55%"  stop-color="#161c25"/>
            <stop offset="100%" stop-color="#070a0e"/>
          </linearGradient>
          <linearGradient id="gRim" x1="0" y1="0" x2="1" y2="1">
            <stop offset="0%"   stop-color="#9ff5e8" stop-opacity=".55"/>
            <stop offset="38%"  stop-color="#2dd4bf" stop-opacity=".15"/>
            <stop offset="100%" stop-color="#38bdf8" stop-opacity=".45"/>
          </linearGradient>
          <radialGradient id="gTop" cx="50%" cy="0%" r="78%">
            <stop offset="0%"   stop-color="#7dd3fc" stop-opacity=".20"/>
            <stop offset="55%"  stop-color="#2dd4bf" stop-opacity=".05"/>
            <stop offset="100%" stop-color="#000"    stop-opacity="0"/>
          </radialGradient>
          <pattern id="pGrip" width="17" height="17" patternUnits="userSpaceOnUse">
            <circle cx="8.5" cy="8.5" r="2.5" fill="#000" opacity=".45"/>
            <circle cx="8.5" cy="9.6" r="2.5" fill="#fff" opacity=".045"/>
          </pattern>
          <filter id="fBlur" x="-35%" y="-35%" width="170%" height="170%">
            <feGaussianBlur stdDeviation="26"/>
          </filter>
          <clipPath id="clipBody"><use href="#shellPath"/></clipPath>
          <path id="shellPath" d="M750,110
            C610,110 430,140 310,196
            C206,244 142,338 132,436
            C120,552 152,672 214,790
            C256,872 306,936 376,956
            C438,974 492,930 532,868
            C578,796 600,714 650,672
            C690,638 718,624 750,624
            C782,624 810,638 850,672
            C900,714 922,796 968,868
            C1008,930 1062,974 1124,956
            C1194,936 1244,872 1286,790
            C1348,672 1380,552 1368,436
            C1358,338 1294,244 1190,196
            C1070,140 890,110 750,110 Z"/>
        </defs>

        <ellipse cx="750" cy="905" rx="590" ry="115" fill="#000" opacity=".6" filter="url(#fBlur)"/>
        <use href="#shellPath" fill="url(#gBody)"/>

        <g clip-path="url(#clipBody)">
          <path d="M0,0 H1500 V540 H0 Z" fill="url(#gTop)"/>
          <ellipse cx="300"  cy="800" rx="215" ry="245" fill="url(#pGrip)" opacity=".5"/>
          <ellipse cx="1200" cy="800" rx="215" ry="245" fill="url(#pGrip)" opacity=".5"/>
          <path d="M310,196 C430,140 610,110 750,110 C890,110 1070,140 1190,196"
                fill="none" stroke="#fff" stroke-opacity=".14" stroke-width="7" stroke-linecap="round"/>
          <path d="M750,110 C737,250 737,430 750,624 C763,430 763,250 750,110 Z" fill="#fff" opacity=".025"/>
          <ellipse cx="750" cy="640" rx="330" ry="70" fill="#000" opacity=".18"/>
        </g>

        <use href="#shellPath" fill="none" stroke="url(#gRim)" stroke-width="5"/>
      </svg>

      <div class="ctl trig" id="btnLT" style="left:19%;top:11%;width:13%;height:7%"><span>LT</span></div>
      <div class="ctl trig" id="btnRT" style="left:81%;top:11%;width:13%;height:7%"><span>RT</span></div>

      <div class="ctl bump" id="btnLB" style="left:23%;top:19%;width:17.5%;height:6.6%"><span>LB</span></div>
      <div class="ctl bump" id="btnRB" style="left:77%;top:19%;width:17.5%;height:6.6%"><span>RB</span></div>

      <div class="ctl cbtn" id="btnGuide" style="left:50%;top:21.5%;width:6%;aspect-ratio:1">
        <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.6" stroke-linecap="round">
          <circle cx="12" cy="12" r="8.6"/><path d="M8.6 8.6l6.8 6.8M15.4 8.6l-6.8 6.8"/>
        </svg>
      </div>
      <div class="ctl cbtn" id="btnView" style="left:42%;top:30%;width:4.6%;aspect-ratio:1">
        <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round">
          <rect x="3.5" y="6.5" width="12" height="11" rx="2"/><path d="M17 10.5l3.5-2v7l-3.5-2z"/>
        </svg>
      </div>
      <div class="ctl cbtn" id="btnMenu" style="left:58%;top:30%;width:4.6%;aspect-ratio:1">
        <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round">
          <path d="M4 7h16M4 12h16M4 17h16"/>
        </svg>
      </div>

      <div class="ctl stick" id="sd" style="left:22%;top:36%"><div class="knob"></div></div>
      <div class="ctl stick" id="sr" style="left:75%;top:60%"><div class="knob"></div></div>

      <div class="ctl dpad" id="dpad" style="left:37.3%;top:59%;width:17%;aspect-ratio:1">
        <i class="dh"></i><i class="dv"></i><i class="dc"></i>
        <div class="dkey up" data-k="up"></div>
        <div class="dkey dn" data-k="dn"></div>
        <div class="dkey lf" data-k="lf"></div>
        <div class="dkey rt" data-k="rt"></div>
      </div>

      <button class="ctl fbtn y" id="btnY" style="left:65%;top:24%">Y</button>
      <button class="ctl fbtn x" id="btnX" style="left:60.5%;top:32%">X</button>
      <button class="ctl fbtn b" id="btnB" style="left:69.5%;top:32%">B</button>
      <button class="ctl fbtn a" id="btnA" style="left:65%;top:40%">A</button>

    </div>
  </main>
</div>

<script>
(function(){
"use strict";
const $ = id => document.getElementById(id);
const call = u => fetch(u,{cache:'no-store'}).then(r=>r.text()).catch(()=>'');
const buzz = ms => { if(navigator.vibrate) try{navigator.vibrate(ms);}catch(_){} };

let stickX=0, stickY=0, keyX=0, keyY=0, gpX=0, gpY=0;
let jx=0, jy=0, stickHoldP=0, rtHeld=false, gpHoldP=0;
let latched=false, dpc=55, rpc=80, synced=false;
let driveBusy=false, driveQueued=false, holdBusy=false, statusBusy=false;
let curBase=0, curEdgeT=12, curObsT=3, curLMode='WALL', curLBase=0, curLEdgeT=10;
let isRecording=false, loopReplay=false;
const ARC = 150.8;

const pad = $('pad');
function sizePad(){
  const wrap = $('padwrap');
  const w = wrap.clientWidth, h = wrap.clientHeight;
  if(!w || !h) return;
  const W = Math.max(260, Math.min(w, h*1.5));
  pad.style.width  = W + 'px';
  pad.style.height = (W/1.5) + 'px';
  pad.style.setProperty('--u', (W/1500) + 'px');
}
window.addEventListener('resize', sizePad);
window.addEventListener('orientationchange', () => setTimeout(sizePad, 180));
if (window.ResizeObserver) new ResizeObserver(sizePad).observe($('padwrap'));
sizePad();

// Coalesced /drive sender prevents queue buildup on ESP32 single-threaded WebServer
function sendDrive(){
  if (driveBusy){ driveQueued = true; return; }
  driveBusy = true;
  fetch('/drive?x=' + jx + '&y=' + jy, {cache:'no-store'})
    .catch(()=>{})
    .finally(() => {
      driveBusy = false;
      if (driveQueued){ driveQueued = false; sendDrive(); }
    });
}

function updateCombinedDrive(){
  const nx = Math.max(-100, Math.min(100, stickX || keyX || gpX));
  const ny = Math.max(-100, Math.min(100, stickY || keyY || gpY));
  const becameZero = (!nx && !ny) && (jx || jy);
  jx = nx; jy = ny;
  if (becameZero) sendDrive();
}

function effectiveHoldPct(){
  if (rtHeld) return rpc;
  return Math.max(stickHoldP, gpHoldP);
}

function sendHold(p){
  if (holdBusy && p > 0) return;
  holdBusy = true;
  fetch('/rhold?p=' + p, {cache:'no-store'})
    .catch(()=>{})
    .finally(() => { holdBusy = false; });
}

// Pointer-ID safe thumbstick (prevents stray second-finger touch from dropping stick)
function makeStick(el, lockX, cb){
  const knob = el.querySelector('.knob');
  let activePid = null;
  function move(e){
    const r = el.getBoundingClientRect();
    let dx = e.clientX - (r.left + r.width/2);
    let dy = e.clientY - (r.top  + r.height/2);
    if (lockX) dx = 0;
    const R = r.width * 0.25;
    const d = Math.hypot(dx, dy) || 1;
    if (d > R){ dx = dx/d*R; dy = dy/d*R; }
    knob.style.transform = 'translate(' + dx + 'px,' + dy + 'px)';
    const nx = dx / R, ny = -dy / R;
    const ex = Math.sign(nx) * Math.pow(Math.abs(nx), 1.35);
    const ey = Math.sign(ny) * Math.pow(Math.abs(ny), 1.35);
    cb(ex, ey);
  }
  el.addEventListener('pointerdown', e => {
    if (activePid !== null) return;
    e.preventDefault();
    activePid = e.pointerId;
    try { el.setPointerCapture(e.pointerId); } catch(_) {}
    el.classList.add('act'); move(e); buzz(8);
  });
  el.addEventListener('pointermove', e => {
    if (e.pointerId === activePid) move(e);
  });
  function end(e){
    if (activePid === null || (e && e.pointerId !== undefined && e.pointerId !== activePid)) return;
    activePid = null; el.classList.remove('act');
    knob.style.transform = 'translate(0,0)';
    cb(0,0);
  }
  el.addEventListener('pointerup', end);
  el.addEventListener('pointercancel', end);
  el.addEventListener('lostpointercapture', end);
}

makeStick($('sd'), false, (x,y) => {
  stickX = Math.round(x*100); stickY = Math.round(y*100);
  updateCombinedDrive();
});
setInterval(() => { if (jx || jy) sendDrive(); }, 95);

makeStick($('sr'), true, (x,y) => {
  const p = y > 0.12 ? Math.max(1, Math.round(y*100)) : 0;
  if (p !== stickHoldP){
    stickHoldP = p;
    sendHold(effectiveHoldPct());
  }
});
// Unified 200 ms keep-alive covers Right Stick, RT trigger, and Bluetooth Gamepad RT!
setInterval(() => {
  const p = effectiveHoldPct();
  if (p > 0) sendHold(p);
}, 200);

function setArc(id, pct){
  $(id).style.strokeDashoffset = (ARC * (1 - pct/100)).toFixed(1);
}
function paintGauges(){
  setArc('gDrive', dpc); $('vDrive').textContent = dpc + '%';
  setArc('gRoll',  rpc); $('vRoll').textContent  = rpc + '%';
}
function chg(which, step){
  if (which === 'd') dpc = Math.max(10, Math.min(100, dpc + step));
  else               rpc = Math.max(10, Math.min(100, rpc + step));
  paintGauges();
  call('/speed?d=' + dpc + '&r=' + rpc);
  buzz(6);
}

function tap(el, fn){
  if (!el) return;
  el.addEventListener('pointerdown', e => {
    e.preventDefault(); e.stopPropagation();
    el.classList.add('act');
    try { el.setPointerCapture(e.pointerId); } catch(_) {}
    buzz(10);
    fn();
  });
  const end = () => el.classList.remove('act');
  el.addEventListener('pointerup', end);
  el.addEventListener('pointercancel', end);
  el.addEventListener('lostpointercapture', end);
}

function setRoller(on){
  latched = !!on;
  $('btnA').classList.toggle('glow', latched);
  call('/roller?on=' + (latched ? 1 : 0));
  const cr = $('chipRoller');
  if (latched){ cr.textContent = 'ROLLER ON'; cr.className = 'chip live'; }
  else        { cr.textContent = 'ROLLER OFF'; cr.className = 'chip'; }
}
function stopAll(){
  latched = false; stickHoldP = 0; rtHeld = false; gpHoldP = 0;
  stickX = stickY = keyX = keyY = jx = jy = 0;
  $('btnA').classList.remove('glow');
  $('btnRT').classList.remove('act');
  call('/stop');
  const cr = $('chipRoller');
  cr.textContent = 'ROLLER OFF'; cr.className = 'chip';
}

$('dpad').querySelectorAll('.dkey').forEach(k => {
  const dir = k.dataset.k;
  tap(k, () => {
    if (dir === 'up') chg('d',  10);
    if (dir === 'dn') chg('d', -10);
    if (dir === 'lf') chg('r', -10);
    if (dir === 'rt') chg('r',  10);
  });
});

tap($('btnA'), () => setRoller(!latched));
tap($('btnB'), stopAll);
tap($('btnX'), () => call('/test?l=1&r=0'));
tap($('btnY'), () => call('/test?l=0&r=1'));

tap($('btnLB'), () => call('/auto'));
tap($('btnRB'), stopAll);
tap($('btnLT'), () => setRoller(!latched));

// Fixed RT trigger: sustained hold refreshed by 200 ms keep-alive interval
(function(){
  const rt = $('btnRT');
  let rtPid = null;
  rt.addEventListener('pointerdown', e => {
    if (rtPid !== null) return;
    e.preventDefault();
    rtPid = e.pointerId;
    try { rt.setPointerCapture(e.pointerId); } catch(_) {}
    rt.classList.add('act'); rtHeld = true;
    buzz(8);
    sendHold(effectiveHoldPct());
  });
  const end = e => {
    if (rtPid === null || (e && e.pointerId !== undefined && e.pointerId !== rtPid)) return;
    rtPid = null; rtHeld = false; rt.classList.remove('act');
    sendHold(effectiveHoldPct());
  };
  rt.addEventListener('pointerup', end);
  rt.addEventListener('pointercancel', end);
  rt.addEventListener('lostpointercapture', end);
})();

const toggleHud = () => {
  const hud = document.querySelector('.hud');
  const on = hud.style.display === 'none';
  hud.style.display = on ? '' : 'none';
  sizePad();
};
const toggleTune = () => $('tuneCard').classList.toggle('show');
tap($('btnView'),  toggleHud);
tap($('btnGuide'), toggleHud);
tap($('btnMenu'),  toggleTune);
$('mToggleTune').addEventListener('click', toggleTune);

// Autopilot runtime tuning controls & panel presets
function paintTuneLabels(){
  $('lbSpd').textContent   = $('slSpd').value + '%';
  $('lbTspd').textContent  = $('slTspd').value + '%';
  $('lbTurn').textContent  = $('slTurn').value + 'ms';
  $('lbShift').textContent = $('slShift').value + 'ms';
  $('lbFwd').textContent   = (Number($('slFwd').value) / 1000).toFixed(1) + 's';
  $('lbLanes').textContent = $('slLanes').value;
}
['Spd','Tspd','Turn','Shift','Fwd','Lanes'].forEach(name => {
  $('sl' + name).addEventListener('input', paintTuneLabels);
});
// Mid-run live speed slider change -> smooth S-curve ramp with zero jump
$('slSpd').addEventListener('change', () => {
  dpc = Number($('slSpd').value); paintGauges();
  call('/autocfg?spd=' + dpc);
});
$('slTspd').addEventListener('change', () => {
  call('/autocfg?tspd=' + $('slTspd').value);
});
function applyTune(){
  const sp = $('slSpd').value, ts = $('slTspd').value;
  const t = $('slTurn').value, s = $('slShift').value, f = $('slFwd').value, l = $('slLanes').value;
  dpc = Number(sp); paintGauges();
  call('/autocfg?spd=' + sp + '&tspd=' + ts + '&turn=' + t + '&shift=' + s + '&fwd=' + f + '&lanes=' + l);
  buzz(12);
}
$('btnSaveTune').addEventListener('click', applyTune);
$('preTopcon').addEventListener('click', () => {
  $('slSpd').value = 55; $('slTspd').value = 72; $('slTurn').value = 830; $('slShift').value = 800; $('slFwd').value = 22000; $('slLanes').value = 9;
  dpc = 55; paintGauges(); paintTuneLabels(); call('/autocfg?preset=610w'); buzz(12);
});
$('preBench').addEventListener('click', () => {
  $('slSpd').value = 45; $('slTspd').value = 68; $('slTurn').value = 860; $('slShift').value = 720; $('slFwd').value = 8500; $('slLanes').value = 4;
  dpc = 45; paintGauges(); paintTuneLabels(); call('/autocfg?preset=bench'); buzz(12);
});
tap($('btnResume'), () => call('/auto?resume=1'));
tap($('btnAbort'), stopAll);

function toggleRecord(){
  call('/teach?cmd=' + (isRecording ? 'rec_stop' : 'rec_start')).then(() => tick());
}
function startReplay(){
  call('/teach?cmd=play&loop=' + (loopReplay ? 1 : 0)).then(() => tick());
}
tap($('btnRec'), toggleRecord);
tap($('btnPlay'), startReplay);
tap($('btnLoop'), () => {
  loopReplay = !loopReplay;
  $('btnLoop').classList.toggle('on', loopReplay);
});
tap($('btnClr'), () => call('/teach?cmd=clear').then(() => tick()));

// Keyboard support (WASD / Arrows / Space Stop / R Roller / G Auto / T Rec / P Replay)
const keys = {};
function syncKeys(){
  keyY = (keys.KeyW || keys.ArrowUp ? 100 : 0) + (keys.KeyS || keys.ArrowDown ? -100 : 0);
  keyX = (keys.KeyD || keys.ArrowRight ? 85 : 0) + (keys.KeyA || keys.ArrowLeft ? -85 : 0);
  updateCombinedDrive();
}
window.addEventListener('keydown', e => {
  if (e.repeat) return;
  if (e.code === 'Space'){ e.preventDefault(); stopAll(); return; }
  if (e.code === 'KeyR'){ setRoller(!latched); return; }
  if (e.code === 'KeyG'){ call('/auto'); return; }
  if (e.code === 'KeyT'){ toggleRecord(); return; }
  if (e.code === 'KeyP'){ startReplay(); return; }
  if (['KeyW','KeyA','KeyS','KeyD','ArrowUp','ArrowDown','ArrowLeft','ArrowRight'].includes(e.code)){
    e.preventDefault(); keys[e.code] = true; syncKeys();
  }
});
window.addEventListener('keyup', e => {
  if (keys[e.code]){ keys[e.code] = false; syncKeys(); }
});

// Physical HTML5 Gamepad API support (Bluetooth Xbox / PS controllers)
let prevGpBtns = [];
function pollGamepad(){
  const gps = navigator.getGamepads ? navigator.getGamepads() : [];
  const gp = gps && gps[0];
  if (gp){
    const ax = Math.abs(gp.axes[0] || 0) > 0.12 ? gp.axes[0] : 0;
    const ay = Math.abs(gp.axes[1] || 0) > 0.12 ? -gp.axes[1] : 0;
    const nx = Math.round(ax * 100), ny = Math.round(ay * 100);
    if (nx !== gpX || ny !== gpY){ gpX = nx; gpY = ny; updateCombinedDrive(); }
    const rtVal = gp.buttons[7] ? Math.round((gp.buttons[7].value || 0) * rpc) : 0;
    const nh = rtVal > 8 ? rtVal : 0;
    if (nh !== gpHoldP){ gpHoldP = nh; sendHold(effectiveHoldPct()); }
    const pressed = i => !!(gp.buttons[i] && gp.buttons[i].pressed);
    const edge = i => pressed(i) && !prevGpBtns[i];
    if (edge(0)) setRoller(!latched);
    if (edge(1) || edge(5)) stopAll();
    if (edge(4)) call('/auto');
    prevGpBtns = gp.buttons.map(b => !!b.pressed);
  }
  requestAnimationFrame(pollGamepad);
}
requestAnimationFrame(pollGamepad);

function paintDist(name, v, isFront){
  const n = Number(v);
  const bar = $('b' + name);
  const surfLeft = !isFront && curLMode === 'SURF';
  if (!isFinite(n) || n >= 999){
    $('v' + name).textContent = (isFront || surfLeft) ? '999 (OPEN)' : 'OPEN';
    bar.style.width = ((isFront && curBase > 0) || (surfLeft && curLBase > 0)) ? '100%' : '0%';
    bar.className = ((isFront && curBase > 0) || (surfLeft && curLBase > 0)) ? 'bad' : '';
    return;
  }
  $('v' + name).textContent = n + ' cm';
  bar.style.width = Math.max(5, 100 - Math.min(95, n * 2)) + '%';
  if (isFront && curBase > 0){
    if (n >= curEdgeT || n <= curObsT) bar.className = 'bad';
    else if (n >= curEdgeT - 1 || n <= curObsT + 1) bar.className = 'warn';
    else bar.className = '';
  } else if (surfLeft && curLBase > 0){
    if (n >= curLEdgeT || n <= Math.max(1, curLBase - 2)) bar.className = 'bad';
    else if (n >= curLEdgeT - 1) bar.className = 'warn';
    else bar.className = '';
  } else {
    bar.className = (!isFront && n <= 6) ? 'warn' : '';
  }
}

async function tick(){
  if (statusBusy) return;
  statusBusy = true;
  let j;
  try {
    const r = await fetch('/status', {cache:'no-store'});
    if (!r.ok) throw new Error('http ' + r.status);
    j = await r.json();
  } catch(e){
    $('dot').classList.remove('on');
    $('linkTxt').textContent = 'OFFLINE';
    statusBusy = false;
    return;
  }
  statusBusy = false;
  $('dot').classList.add('on');
  $('linkTxt').textContent = 'LINKED';

  if (!synced){
    dpc = Number(j.spd || j.dp) || 55;
    rpc = Number(j.rp) || 80;
    if (j.spd)     $('slSpd').value   = j.spd;
    if (j.tspd)    $('slTspd').value  = j.tspd;
    if (j.turnMs)  $('slTurn').value  = j.turnMs;
    if (j.shiftMs) $('slShift').value = j.shiftMs;
    if (j.fwdMs)   $('slFwd').value   = j.fwdMs;
    if (j.lanes)   $('slLanes').value = j.lanes;
    paintTuneLabels();
    synced = true; paintGauges();
  }

  latched = !!j.roller;
  $('btnA').classList.toggle('glow', latched);

  curBase   = Number(j.base)   || 0;
  curEdgeT  = Number(j.edgeT)  || 12;
  curObsT   = Number(j.obsT)   || 3;
  curLMode  = j.lmode || 'WALL';
  curLBase  = Number(j.lbase)  || 0;
  curLEdgeT = Number(j.ledgeT) || 10;
  $('mBase').textContent   = curBase > 0 ? ('BASE: ' + curBase + ' cm') : 'BASE: UNCAL';
  $('mThresh').textContent = 'EDGE ≥' + curEdgeT + ' · OBS ≤' + curObsT;
  $('mLeftMode').textContent = curLMode === 'SURF'
    ? ('SURF (BASE ' + curLBase + ' · EDGE ≥' + curLEdgeT + ')')
    : 'MODE: WALL GUARD';

  const eb = $('errBox');
  const faultCode = (j.fault && j.fault !== 'NONE') ? j.fault : (j.err || '');
  if (faultCode.length > 0){
    eb.textContent = '⚠ FAULT: ' + faultCode + (j.faultClear ? ' (READY TO RESUME)' : ' (ACTIVE)');
    eb.classList.add('show');
  } else if (j.mRetreat){
    eb.textContent = '⚠ HAZARD GUARD: Auto-retreating from edge/obstacle danger zone';
    eb.classList.add('show');
  } else if (j.repPaused){
    eb.textContent = '⚠ REPLAY PAUSED: Unexpected hazard retreated safely — clear path & press REPLAY';
    eb.classList.add('show');
  } else if (j.spdWarn){
    eb.textContent = '⚠ SPEED FLOOR: ' + (j.spd || dpc) + '% maps <90 PWM → running at min moving PWM (90)';
    eb.classList.add('show');
  } else {
    eb.classList.remove('show');
  }

  isRecording = !!j.rec;
  const segs = Number(j.segs) || 0;
  const segIdx = Number(j.segIdx) || 0;
  const btnRec = $('btnRec');
  btnRec.textContent = isRecording ? '■ END REC' : '● REC PATH';
  btnRec.classList.toggle('live', isRecording);

  const pq = $('pillQueue');
  if (isRecording){
    pq.textContent = 'REC · ' + segs + ' SEG';
    pq.className = 'tpill rec';
  } else if (j.rep){
    pq.textContent = 'PLAY ' + segIdx + '/' + segs;
    pq.className = 'tpill ok';
  } else {
    pq.textContent = segs + ' SEGS';
    pq.className = segs > 0 ? 'tpill ok' : 'tpill';
  }

  const pg = $('pillGuard');
  if (j.mRetreat || j.mBlock){
    pg.textContent = j.mRetreat ? 'AUTO-RETREAT' : 'FWD BLOCKED';
    pg.className = 'tpill warn';
  } else if (j.mArmed || j.autoEdge){
    pg.textContent = 'GUARD ARMED';
    pg.className = 'tpill ok';
  } else {
    pg.textContent = 'GUARD STANDBY';
    pg.className = 'tpill';
  }

  const mode = j.mode || (j.auto ? 'AUTO' : 'MANUAL');
  const ovBar = $('ovBar');
  if (mode === 'OVERRIDE' || mode === 'FAULT'){
    ovBar.classList.add('show');
  } else {
    ovBar.classList.remove('show');
  }

  const cm = $('chipMode');
  const ph = j.phase || '';
  if (mode === 'FAULT'){ cm.textContent = 'FAULT · ' + (faultCode || 'STOPPED'); cm.className = 'chip bad'; }
  else if (mode === 'OVERRIDE'){ cm.textContent = 'OVERRIDE · ' + ph; cm.className = 'chip warn'; }
  else if (j.low){ cm.textContent = 'LOW BATTERY'; cm.className = 'chip bad'; }
  else if (mode === 'REPLAY'){
    cm.textContent = 'REPLAY · ' + ph + (segs ? (' ' + segIdx + '/' + segs) : '');
    cm.className = 'chip live';
  } else if (mode === 'AUTO' && ph === 'CAL'){ cm.textContent = 'AUTO · CALIBRATING'; cm.className = 'chip warn'; }
  else if (mode === 'AUTO' && ph === 'CHECK'){ cm.textContent = 'AUTO · HAZARD CHECK'; cm.className = 'chip warn'; }
  else if (mode === 'AUTO'){
    const ln = j.lane ? (' ' + j.lane + '/' + (j.lanes || 9)) : '';
    cm.textContent = 'AUTO · ' + ph + ln;
    cm.className = 'chip live';
  } else if (isRecording){
    cm.textContent = 'MANUAL · REC (' + segs + ')';
    cm.className = 'chip warn';
  } else if (j.mRetreat){
    cm.textContent = 'MANUAL · RETREAT';
    cm.className = 'chip warn';
  } else if (ph === 'DONE' || j.done){
    cm.textContent = 'DONE · READY'; cm.className = 'chip live';
  } else {
    cm.textContent = j.mArmed ? 'MANUAL · GUARDED' : 'MANUAL'; cm.className = 'chip';
  }

  const cr = $('chipRoller');
  if (j.roller || j.hold){ cr.textContent = 'ROLLER ON'; cr.className = 'chip live'; }
  else { cr.textContent = 'ROLLER OFF'; cr.className = 'chip'; }

  paintDist('Front', j.df, true);
  paintDist('Left',  j.dl, false);
}

setInterval(tick, 350);
tick();
paintGauges();
})();
</script>
</body></html>
)HTML";
