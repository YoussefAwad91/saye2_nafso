#pragma once
static const char page[]=R"PAGE(<!doctype html>
<html lang="en"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<meta name="theme-color" content="#f3f2ea"><title>Saye2Nafso • Drive</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#f3f2ea;color:#19221f;font:15px "Segoe UI",sans-serif;touch-action:manipulation}
main{max-width:520px;margin:auto;padding:14px 15px max(24px,env(safe-area-inset-bottom))}
header,.row,.tabs,.metrics,.head{display:flex;align-items:center;justify-content:space-between;gap:8px}
header{margin:3px 0 15px}h1{font-size:23px;letter-spacing:-1.3px;line-height:1;margin:0;font-weight:850;font-style:italic}
.mark{transform:skewX(-22deg);display:inline-block;width:6px;height:17px;background:#f25326;box-shadow:8px 0 #f25326,16px 0 #f25326;margin:0 24px 0 4px}
small,.tag,.readout b,th{font:600 11px ui-monospace,monospace;letter-spacing:1px;text-transform:uppercase}
#net{display:flex;align-items:center;gap:6px;font-size:12px;font-weight:bold}
#net:before{content:"";background:#e46236;width:8px;height:8px;border-radius:50%}
#net.live:before{background:#168756}
.cluster{border-radius:20px;background:#17221f;color:#fbfbf4;padding:16px 13px 11px;box-shadow:0 3px 0 #101815}
.metrics>div{text-align:center;flex:1;min-width:0}
.metrics small{color:#b9c5c0;letter-spacing:.8px}
.metrics b{font:700 clamp(24px,7vw,36px)/1.3 ui-monospace,monospace;display:block;letter-spacing:-1.5px}
.metrics .distance{border-inline:1px solid #43514a;color:#d5fa78}
.graph{height:5px;background:#43504a;margin:5px 8px;border-radius:5px;overflow:hidden}
.graph i{display:block;height:100%;background:#d5fa78;width:0}
#info{display:block;text-align:center;line-height:1.3;color:#d8dfda;font-size:13px;margin-top:9px;border-top:1px solid #35443e;padding-top:9px}
button,input{font:inherit;color:inherit;cursor:pointer;touch-action:manipulation}
button{border:none;font-weight:700;user-select:none;-webkit-user-select:none;-webkit-tap-highlight-color:transparent}
button:disabled{opacity:.52;cursor:default}
.drive{margin:17px 0 10px}
#arm{background:#20342c;color:white;border-radius:12px;min-height:46px;padding:8px 16px}
#arm.active{background:#cde975;color:#162316}
.tabs{gap:2px;background:#e3e4db;border-radius:12px;padding:4px}
.tabs button{padding:10px 12px;background:transparent;border-radius:9px;font-size:14px;color:#56605b}
.tabs [aria-pressed=true]{background:#fffefa;color:#17221f;box-shadow:0 1px 4px #13201922}
.speed{margin:14px 0 6px}.presets{margin-top:4px}.presets button{flex:1;min-height:40px;border-radius:10px;background:#e3e4db;font-size:14px}.presets [aria-pressed=true]{background:#17221f;color:#fbfbf4}
.speed output{font:700 22px ui-monospace,monospace}
input{width:100%;margin:1px 0;height:34px;accent-color:#ed5529;touch-action:none}
.pad{display:grid;grid-template-columns:repeat(3,1fr);grid-auto-rows:clamp(60px,9.6svh,90px);gap:9px;touch-action:none;-webkit-touch-callout:none;user-select:none;-webkit-user-select:none}
.pad button{background:#fffefa;display:flex;align-items:center;justify-content:center;flex-direction:column;gap:3px;border-radius:17px;border:1px solid #d5d9ce;box-shadow:0 3px #cdd1c7;touch-action:none;font-size:12px}
.pad svg{width:28px;height:28px;pointer-events:none}
.pad button.down{background:#d5fa78;transform:translateY(2px);box-shadow:none}
.pad #stop{background:#d83b1f;color:white;font-size:16px;letter-spacing:.5px;border:1px solid #b8321b;box-shadow:0 3px #aa321b;grid-area:2/2}
#stop i{width:17px;height:17px;background:#fff;border-radius:3px}
.pad .wheel{grid-column:span 1}
.hint{color:#4b5b53;text-align:center;font-size:13px;margin:14px 0}
section.tele{margin-top:16px;border-top:1px solid #ced3c8;padding:14px 0}
h2{font-size:17px;letter-spacing:-.4px;margin:0}
table{width:100%;border-collapse:collapse;margin-top:8px}
td,th{padding:8px 0;text-align:right;font-variant-numeric:tabular-nums;border-bottom:1px solid #dfe1d8}
td:not(:first-child){font:14px ui-monospace,monospace}
td:first-child,th:first-child{text-align:left;color:#536058}
.warn{color:#a92f1c}
#detail{font-size:13px;color:#57635b;line-height:1.5}
@media(max-width:360px){.tabs button{padding:9px}#arm{padding:6px 10px}main{padding-inline:10px}}
@media(orientation:landscape) and (min-width:640px){main{display:grid;grid-template-columns:1fr 1fr;column-gap:20px;max-width:920px}header{grid-column:1/-1}.drive{margin-top:0}.pad{grid-auto-rows:62px}.speed{margin:10px 0}.controls{grid-column:2;grid-row:2/4}.tele{grid-column:1}}
</style></head><body>
<main>
<header><h1><i class="mark"></i>Saye2Nafso</h1><span id="net">Connecting</span></header>
<div class="readout">
<div class="cluster"><div class="metrics">
<div><small>Left RPM</small><b id="rpm0">—</b><div class="graph"><i id="bar0"></i></div></div>
<div class="distance"><small>Front cm</small><b id="range">—</b></div>
<div><small>Right RPM</small><b id="rpm1">—</b><div class="graph"><i id="bar1"></i></div></div>
</div><div id="info" role="status">Waiting for rover</div></div>
<div class="speed"><div class="row"><label for="speed"><strong>Speed</strong> <small>% of full power</small></label><output id="percent">20%</output></div>
<input id="speed" type="range" min="0" max="100" step="1" value="20">
<div class="row presets" id="presets"><button>20%</button><button>40%</button><button>60%</button><button>80%</button><button>100%</button></div></div>
</div>
<div class="controls">
<div class="row drive"><div class="tabs"><button id="drive" aria-pressed="true">Drive</button><button id="wheels" aria-pressed="false">Wheels</button></div>
<button id="arm" disabled>Enable drive</button></div>
<div class="pad" id="pad"><button id="stop"><i></i>STOP</button></div>
<div class="hint">Hold to move · Release to stop · STOP disables drive</div>
</div>
<section class="tele"><div class="head"><h2>Wheel feedback</h2><small id="link">—</small></div>
<table><thead><tr><th>Motor</th><th>Left</th><th>Right</th></tr></thead><tbody>
<tr><td>Applied PWM</td><td id="p0">—</td><td id="p1">—</td></tr>
<tr><td>Encoder counts</td><td id="c0">—</td><td id="c1">—</td></tr>
<tr><td>Invalid edges</td><td id="bad0">—</td><td id="bad1">—</td></tr></tbody></table>
</section>
<section class="tele"><div class="head"><h2>Motion sensor</h2><small id="temp">—</small></div>
<table><thead><tr><th>IMU</th><th>X</th><th>Y</th><th>Z</th></tr></thead><tbody>
<tr><td>Accel · m/s²</td><td id="a0">—</td><td id="a1">—</td><td id="a2">—</td></tr>
<tr><td>Gyro · °/s</td><td id="g0">—</td><td id="g1">—</td><td id="g2">—</td></tr></tbody></table>
<p id="detail">Manual control only. Front distance is informational. No automatic braking or battery monitor.</p>
</section></main>
<script>
const $=id=>document.getElementById(id), pad=$('pad'), arm=$('arm'), slider=$('speed');
let socket=null, data=null, held=null, last=0, seq=0, active=false, pending=false, rearm=false, token=0, enabled=false;
const drive=[['Veer left',.4,1,-45],['Forward',1,1,0],['Veer right',1,.4,45],
 ['Spin left',-1,1,-90],['Spin right',1,-1,90],
 ['Back left',-.4,-1,-135],['Reverse',-1,-1,180],['Back right',-1,-.4,135]];
const wheels=[['Left fwd',1,0,0,'1/1'],['Right fwd',0,1,0,'1/3'],
 ['Left back',-1,0,180,'3/1'],['Right back',0,-1,180,'3/3']];
function send(cmd){
 if(socket?.readyState===1){socket.send(cmd);return true}
 return false;
}
function release(){
 if(!held)return;
 held.el.classList.remove('down');held=null;
 if(active)tick();
}
function stop(){
 active=pending=rearm=false;enabled=false;
 release();send('STOP');paint();
}
function fresh(){return data && performance.now()-last<350 && socket?.readyState===1}
function tick(){
 if(!fresh()){if(active||pending)stop();else send('GET');return}
 if(!active){send('GET');return}
 const v=Number(slider.value);
 const a=held?Math.round(held.l*v):0, b=held?Math.round(held.r*v):0;
 send(['DRIVE',data.epoch,data.ms,token,++seq,a,b].join(' '));
}
function controls(mode){
 release();
 for(const el of [...pad.querySelectorAll('[data-move]')])el.remove();
 $('drive').setAttribute('aria-pressed',String(mode===drive));
 $('wheels').setAttribute('aria-pressed',String(mode===wheels));
 for(const [label,l,r,rot,area] of mode){
  const el=document.createElement('button');el.dataset.move=label;
  el.innerHTML='<svg viewBox="0 0 32 32" fill="none" stroke="currentColor" stroke-width="3.3" stroke-linecap="round" stroke-linejoin="round" style="transform:rotate('+rot+'deg)"><path d="M6 14 16 4l10 10M16 5v22"/></svg>'+label;
  if(area)el.style.gridArea=area;
  pad.append(el);
  el.onpointerdown=e=>{
   if(e.button!==0||!active||!fresh()||held||!enabled)return;
   e.preventDefault();el.setPointerCapture(e.pointerId);
   held={el,l,r,id:e.pointerId};el.classList.add('down');tick();
  };
  el.onpointerup=el.onlostpointercapture=el.onpointercancel=e=>{if(held?.id===e.pointerId)release()};
  el.onpointermove=e=>{
   if(held?.id!==e.pointerId)return;
   const b=el.getBoundingClientRect();
   if(e.clientX<b.left||e.clientX>b.right||e.clientY<b.top||e.clientY>b.bottom)release();
  };
 }
 paint();
}
function text(id,value){$(id).textContent=value}
function paint(){
 const d=fresh()?data:null;
 const owner=d?.owner, blocked=owner&&!active;
 $('net').className=d?'live':'';
 text('net',d?'Connected':'Offline');
 text('link',!d?'—':owner===2?'UART':owner===1?'Phone':'Idle');
 arm.disabled=!d||pending||!!blocked;
 arm.className=active?'active':'';
 arm.textContent=d?.fault?'Clear & enable':active?'Disable':pending?'Enabling…':'Enable drive';
 enabled=!!(d&&active&&!d.fault);
 for(const el of pad.querySelectorAll('[data-move]'))el.disabled=!enabled;
 text('info',!d?'Drive off · No live signal':d.fault|| (blocked?(owner===2?'Pi has control':'Another tab has control'):active?(held?held.el.dataset.move:'Ready · Hold a direction'):'Stopped · Enable drive to begin'));
 for(let i=0;i<2;i++){
  text('rpm'+i,d?Math.round(d.rpm[i]):'—');
  text('p'+i,d?d.pwm[i]+'%':'—');text('c'+i,d?d.counts[i]:'—');text('bad'+i,d?d.bad[i]:'—');
  $('bar'+i).style.width=(d?Math.abs(d.pwm[i]):0)+'%';
 }
 text('range',d?.mm!=null?(d.mm/10).toFixed(1):'—');
 const imu=d?.imu;
 text('temp',imu?imu[3].toFixed(1)+' °C':d?'Unavailable':'—');
 for(let i=0;i<3;i++){
  text('a'+i,imu?imu[i].toFixed(2):'—');
  text('g'+i,imu?(imu[4+i]*180/Math.PI).toFixed(2):'—');
 }
}
function connect(){
 const ws=socket=new WebSocket('ws://'+location.host+'/link');
 ws.onopen=()=>send('GET');
 ws.onmessage=e=>{
  if(ws!==socket)return;
  const next=JSON.parse(e.data);
  if(next.v!==1){stop();ws.close();return}
  const mine=next.owner===1&&next.client===token;
  if(pending&&mine&&next.ok){pending=false;active=true;seq=0}
  // One late command is ignored by the rover and is no reason to give up control.
  if(active&&(!mine||next.fault)){active=false;release()}
  if(pending&&!mine&&(next.fault||!next.ok||next.owner))pending=false;
  data=next;last=performance.now();
  if(rearm){rearm=false;if(next.ok&&!next.fault&&!next.owner)enable()}
  paint();
 };
 ws.onclose=()=>{
  if(ws!==socket)return;
  active=pending=rearm=false;release();data=null;paint();setTimeout(connect,900);
 };
 ws.onerror=()=>ws.close();
}
arm.onclick=()=>{
 if(!fresh()||pending)return;
 if(active){stop();return}
 if(data.fault){rearm=send('RESET '+data.epoch+' '+data.ms);return}
 enable();
};
function enable(){
 token=crypto.getRandomValues(new Uint32Array(1))[0]||1;
 pending=true;paint();
 send('ARM '+data.epoch+' '+data.ms+' '+token);
}
$('drive').onclick=()=>controls(drive);
$('wheels').onclick=()=>controls(wheels);
slider.oninput=()=>{
 text('percent',slider.value+'%');
 for(const b of $('presets').children)b.setAttribute('aria-pressed',String(b.textContent===slider.value+'%'));
 if(active)tick();
};
for(const b of $('presets').children)b.onclick=()=>{slider.value=parseInt(b.textContent);slider.oninput()};
slider.oninput();
$('stop').onpointerdown=e=>{e.preventDefault();stop()};
$('stop').onclick=e=>{if(!e.detail)stop()};
pad.oncontextmenu=e=>e.preventDefault();
window.addEventListener('blur',()=>{if(active||pending)stop()});
window.addEventListener('pagehide',()=>{if(active||pending)stop()});
document.addEventListener('visibilitychange',()=>{if(document.hidden&&(active||pending))stop()});
window.addEventListener('keydown',e=>{if(e.key==='Escape')stop()});
setInterval(()=>{if(!fresh())paint();tick();if(data&&performance.now()-last>1200)socket.close()},75);
controls(drive);connect();
</script></body></html>)PAGE";
