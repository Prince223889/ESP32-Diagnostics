// Page web du robot (fichier separe pour que le preprocesseur Arduino ne lise pas le JavaScript)
#pragma once
#include <Arduino.h>
const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html lang="fr"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no"><title>Robot</title>
<style>
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0;background:#14171c;color:#eef0f3;font:15px system-ui,sans-serif;padding:8px}
.wrap{display:grid;gap:8px;max-width:1100px;margin:auto}
@media (orientation:landscape){.wrap{grid-template-columns:minmax(0,1fr) minmax(0,1.25fr);align-items:start}#jw{position:sticky;top:8px}}
.card{background:#1f242b;border-radius:12px;padding:8px}
#etat{display:block;text-align:center;padding:7px;border-radius:10px;font-weight:700;background:#555;font-size:16px}
#jw{display:flex;flex-direction:column;gap:8px}
#joy{width:min(72vw,62vh,300px);aspect-ratio:1;border-radius:50%;background:#1f242b;border:3px solid #313843;margin:auto;position:relative;touch-action:none}
#bal{width:34%;height:34%;border-radius:50%;background:#f2c218;position:absolute;left:33%;top:33%}
.g{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:6px}
.g2{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:6px}
button{min-height:44px;border:0;border-radius:10px;background:#2a313a;color:#eef0f3;font-weight:700;font-size:14px;padding:4px;touch-action:manipulation;user-select:none;-webkit-user-select:none}
button.on{background:#f2c218;color:#111}
#stop{background:#d63a3a;font-size:20px;min-height:54px}#arm{background:#2f9e5b;font-size:18px;min-height:54px}
.st{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:6px}
.st div{background:#1f242b;border-radius:10px;padding:5px 8px}
.st b{display:block;font-size:19px}.st span{font-size:12px;color:#9aa3af}
canvas{width:100%;height:70px;display:block}
details{background:#1f242b;border-radius:12px;padding:8px}summary{font-weight:700;font-size:16px;padding:4px 0}
label{display:block;margin:8px 0 0;font-size:14px}input[type=range]{width:100%;height:30px}
.h{font-size:13px;color:#9aa3af;margin:4px 0}
#msg{min-height:18px;color:#f2c218;font-weight:700;text-align:center;font-size:14px}
</style></head><body><div class="wrap">
<div id="jw">
<span id="etat">Connexion...</span>
<div class="g2" id="conds"><button data-c="0">Équilibre (au sol)</button><button data-c="1">Roues (sur support)</button></div>
<div id="joy"><div id="bal"></div></div>
<div class="g2"><button id="stop">STOP</button><button id="arm">ARMER</button></div>
<div id="msg"></div>
</div>
<div style="display:flex;flex-direction:column;gap:8px">
<div class="st"><div><b id="a">0</b><span>angle °</span></div><div><b id="v">0</b><span>vitesse m/s</span></div><div><b id="p">0</b><span>PWM G / D</span></div><div><b id="x">0</b><span>position m</span></div></div>
<div class="card"><canvas id="c"></canvas></div>
<div class="card"><div class="h">Mode</div><div class="g" id="modes"></div>
<div class="h" style="margin-top:8px">Figures (robot armé)</div><div class="g" id="figs"></div></div>
<details><summary>Test des moteurs (roues en l'air, robot désarmé)</summary>
<div class="h">Maintiens un bouton appuyé : la roue tourne tant que tu appuies.</div>
<div class="g2"><button data-t="0,1">Gauche ▲ avant</button><button data-t="1,1">Droite ▲ avant</button>
<button data-t="0,-1">Gauche ▼ arrière</button><button data-t="1,-1">Droite ▼ arrière</button></div>
<label>Puissance du test : <b id="tpv">50</b> %<input type="range" id="tp" min="10" max="80" step="5" value="50"></label>
<div class="h">Encodeurs : gauche <b id="cg">0</b> · droit <b id="cd">0</b> (doivent MONTER quand la roue va en avant)</div></details>
<details><summary>Sens (si quelque chose est à l'envers)</summary>
<div class="h">Robot désarmé. Appuie pour inverser, puis « Enregistrer ».</div>
<div class="g" id="sens"></div>
<div class="h">Angle : doit être + quand le robot penche en avant. Rotation : + en tournant à gauche (cap affiché : <b id="cap">0</b>°).</div></details>
<details><summary>Réglages PID</summary><div id="pid"></div></details>
<div class="g"><button id="save">Enregistrer</button><button id="zero">Calibrer le zéro</button><button id="reload">Recharger</button></div>
<div class="h">« Calibrer le zéro » : robot désarmé, tiens-le droit à son point d'équilibre, puis appuie. Puis « Enregistrer ».</div>
</div></div>
<script>
{
const $=i=>document.getElementById(i),q=u=>fetch(u).catch(()=>{});
const MODES=["Normal","Douceur (verre)","Sport"],FIGS=["Tour 360°","Aller-retour","Carré","Danse","Slalom"];
const SENS=[["angle","Angle"],["mg","Moteur G"],["md","Moteur D"],["eg","Encodeur G"],["ed","Encodeur D"],["lacet","Rotation"]];
const P=[["kp","Kp angle",0,300,1],["kd","Kd angle",0,15,0.1],["ki","Ki angle",0,200,1],["kv","Kv vitesse",0,30,0.1],["kx","Kx position",0,20,0.1],["kc","Kc cap",0,10,0.1],["kcd","Kcd cap",0,3,0.05],["mort","Zone morte (démarrage moteur)",0,80,1]];
$("modes").innerHTML=MODES.map((m,i)=>`<button data-m="${i}">${m}</button>`).join("");
$("figs").innerHTML=FIGS.map((m,i)=>`<button data-f="${i}">${m}</button>`).join("");
$("sens").innerHTML=SENS.map(s=>`<button data-s="${s[0]}">${s[1]} <span id="s_${s[0]}"></span></button>`).join("");
$("pid").innerHTML=P.map(p=>`<label>${p[1]} : <b id="o_${p[0]}"></b><input type="range" id="r_${p[0]}" min="${p[2]}" max="${p[3]}" step="${p[4]}"></label>`).join("");
document.querySelectorAll("[data-m]").forEach(b=>b.onclick=()=>q("/m?n="+b.dataset.m));
let T={e:0,d:0,o:1};
const msg=t=>{$("msg").textContent=t;clearTimeout(msg.t);msg.t=setTimeout(()=>$("msg").textContent="",4000);};
document.querySelectorAll("[data-f]").forEach(b=>b.onclick=()=>{if(T.d!==1&&T.e!==2){msg("Arme d'abord le robot (ou passe en mode Roues)");return;}q("/f?n="+b.dataset.f);});
document.querySelectorAll("[data-c]").forEach(b=>b.onclick=()=>{q("/cond?n="+b.dataset.c);msg(b.dataset.c==="1"?"Mode Roues : le joystick fait tourner les roues":"Mode Équilibre : tiens le robot droit puis ARMER");});
function showCfg(c){P.forEach(p=>{$("r_"+p[0]).value=c[p[0]];$("o_"+p[0]).textContent=c[p[0]];});SENS.forEach(s=>$("s_"+s[0]).textContent=c[s[0]]>0?"(+)":"(inversé)");}
function cfg(){fetch("/cfg").then(r=>r.json()).then(showCfg).catch(()=>{});}
document.querySelectorAll("[data-s]").forEach(b=>b.onclick=()=>fetch("/sens?n="+b.dataset.s).then(r=>r.json()).then(showCfg).catch(()=>{}));
$("stop").onclick=()=>q("/s");$("arm").onclick=()=>{if(T.d===1){msg("En mode Roues, pas besoin d'armer");return;}q("/arm");msg("Tiens-le droit : il s'arme dès qu'il est droit (5 s)");};$("save").onclick=()=>q("/save");$("zero").onclick=()=>q("/zero");$("reload").onclick=cfg;cfg();
P.forEach(p=>{const r=$("r_"+p[0]);r.addEventListener("input",()=>$("o_"+p[0]).textContent=r.value);r.addEventListener("change",()=>q(`/p?${p[0]}=${r.value}`));});
$("tp").oninput=()=>$("tpv").textContent=$("tp").value;
// joystick
let jv=0,jr=0,act=false,test=null;const J=$("joy"),B=$("bal");
function mv(e){const r=J.getBoundingClientRect(),R=r.width/2-r.width*0.17;let dx=(e.clientX-r.left-r.width/2)/R,dy=(e.clientY-r.top-r.height/2)/R;
 const n=Math.hypot(dx,dy);if(n>1){dx/=n;dy/=n;}jv=-dy;jr=-dx;B.style.left=(33+dx*33)+"%";B.style.top=(33+dy*33)+"%";}
J.addEventListener("pointerdown",e=>{act=true;J.setPointerCapture(e.pointerId);mv(e);});
J.addEventListener("pointermove",e=>{if(act)mv(e);});
const fin=()=>{act=false;jv=jr=0;B.style.left="33%";B.style.top="33%";};
J.addEventListener("pointerup",fin);J.addEventListener("pointercancel",fin);
// test moteurs : bouton maintenu
document.querySelectorAll("[data-t]").forEach(b=>{const[c,s]=b.dataset.t.split(",").map(Number);
 const on=e=>{e.preventDefault();test=[c,s];b.classList.add("on");},off=()=>{test=null;b.classList.remove("on");};
 b.addEventListener("pointerdown",on);["pointerup","pointerleave","pointercancel"].forEach(t=>b.addEventListener(t,off));});
// boucle : une requete a la fois (joystick ou test) -> telemetrie en retour
const C=$("c"),X=C.getContext("2d"),H=[];
const ET=["Désarmé : tiens-le droit","Armement...","Armé","Tombé : relève-le"],COL=["#555","#c99d00","#2f9e5b","#d63a3a"];
function maj(t){T=t;
 $("a").textContent=t.a.toFixed(1);$("v").textContent=t.v.toFixed(2);$("p").textContent=Math.round(t.pg)+" / "+Math.round(t.pd);$("x").textContent=t.x.toFixed(2);
 $("cg").textContent=t.cg;$("cd").textContent=t.cd;$("cap").textContent=Math.round(t.c);
 let txt=ET[t.e],col=COL[t.e];
 if(t.d===1){txt="Mode ROUES : le joystick pilote les roues";col="#1f5fbf";}
 else if(!t.o){txt="MPU absent : vérifie SDA 21 / SCL 22";col="#d63a3a";}
 else if(t.e===1){txt="Armement... tiens-le droit (angle "+t.a.toFixed(1)+"°)";}
 else if(t.e===0)txt="Désarmé : tiens-le droit puis ARMER (angle "+t.a.toFixed(1)+"°)";
 if(t.f>=0)txt+=" · "+FIGS[t.f];
 $("etat").textContent=txt;$("etat").style.background=col;
 document.querySelectorAll("[data-m]").forEach(b=>b.classList.toggle("on",+b.dataset.m===t.m));
 document.querySelectorAll("[data-c]").forEach(b=>b.classList.toggle("on",+b.dataset.c===t.d));
 H.push(t.a);if(H.length>150)H.shift();
 C.width=C.clientWidth;C.height=C.clientHeight;X.strokeStyle="#313843";X.beginPath();X.moveTo(0,C.height/2);X.lineTo(C.width,C.height/2);X.stroke();
 X.strokeStyle="#f2c218";X.lineWidth=2;X.beginPath();H.forEach((a,i)=>{const px=i*C.width/149,py=C.height/2-a*C.height/30;i?X.lineTo(px,py):X.moveTo(px,py);});X.stroke();
}
function boucle(){
 const pw=Math.round($("tp").value*2.55);
 const u=test?`/mt?c=${test[0]}&p=${test[1]*pw}`:`/j?v=${jv.toFixed(2)}&r=${jr.toFixed(2)}`;
 const ctl=new AbortController(),to=setTimeout(()=>ctl.abort(),800);
 fetch(u,{signal:ctl.signal}).then(r=>r.json()).then(maj)
  .catch(()=>{$("etat").textContent="Pas de connexion au robot";$("etat").style.background="#555";})
  .finally(()=>{clearTimeout(to);setTimeout(boucle,60);});
}
boucle();
}
</script></body></html>
)HTML";
