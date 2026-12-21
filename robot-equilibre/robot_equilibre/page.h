// Pages web du robot (fichier separe pour que le preprocesseur Arduino ne lise pas le JavaScript)
#pragma once
#include <Arduino.h>

const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html lang="fr"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no"><title>Robot</title>
<style>
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0;background:#14171c;color:#eef0f3;font:15px system-ui,sans-serif;padding:8px}
.wrap{display:grid;gap:8px;max-width:1100px;margin:auto}
@media (orientation:landscape){.wrap{grid-template-columns:minmax(0,1fr) minmax(0,1.25fr);align-items:start}#jw{position:sticky;top:8px;gap:6px}
#joy{width:min(46vh,280px)}#etat{font-size:13px;padding:5px}#stop,#arm{min-height:44px}#jw .g2 button{min-height:40px}}
.card,details{background:#1f242b;border-radius:12px;padding:8px}
summary{font-weight:700;font-size:16px;padding:4px 0}
#etat{display:block;text-align:center;padding:8px;border-radius:10px;font-weight:700;background:#555;font-size:16px}
#prog{height:6px;border-radius:3px;background:#f2c218;width:0;transition:width .1s}
#jw{display:flex;flex-direction:column;gap:8px}
#joy{width:min(72vw,58vh,300px);aspect-ratio:1;border-radius:50%;background:#1f242b;border:3px solid #313843;margin:auto;position:relative;touch-action:none}
#bal{width:34%;height:34%;border-radius:50%;background:#f2c218;position:absolute;left:33%;top:33%}
.g{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:6px}
.g2{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:6px}
button{min-height:44px;border:0;border-radius:10px;background:#2a313a;color:#eef0f3;font-weight:700;font-size:14px;padding:4px;touch-action:manipulation;user-select:none;-webkit-user-select:none}
button.on{background:#f2c218;color:#111}
#stop{background:#d63a3a;font-size:20px;min-height:54px}#arm{background:#2f9e5b;font-size:15px;min-height:54px}
.st{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:6px}
.st div{background:#1f242b;border-radius:10px;padding:5px 8px}
.st b{display:block;font-size:19px}.st span{font-size:12px;color:#9aa3af}
canvas{width:100%;height:70px;display:block}
label{display:block;margin:8px 0 0;font-size:14px}input[type=range]{width:100%;height:30px}
.h{font-size:13px;color:#9aa3af;margin:4px 0}
.msg{min-height:18px;color:#f2c218;font-weight:700;font-size:14px;margin:4px 0}
a{color:#f2c218}
</style></head><body><div class="wrap">
<div id="jw">
<span id="etat">Connexion...</span><div id="prog"></div>
<div class="g2"><button id="stop">STOP</button><button id="arm">Autoriser l'armement</button></div>
<div class="g2"><button data-c="0">Équilibre (au sol)</button><button data-c="1">Roues (sur support)</button></div>
<div class="msg" id="msg"></div>
<div id="joy"><div id="bal"></div></div>
<div class="h" id="jrx" style="text-align:center">Le robot reçoit : —</div>
</div>
<div style="display:flex;flex-direction:column;gap:8px">
<details id="mer" open><summary>Mise en route (à faire une fois)</summary>
<div class="h"><b>1.</b> Tiens le robot <b>bien droit</b>, immobile, puis appuie. Astuce : pose ton téléphone à plat contre le côté du robot avec une appli « niveau à bulle » (90°). <b>Si tu as bougé ou refixé le MPU, refais les étapes 1 et 2.</b></div>
<button id="c1" style="width:100%">Étape 1 : robot DROIT</button>
<div class="h"><b>2.</b> Penche-le <b>vers l'AVANT</b> d'environ 30°, immobile, puis appuie :</div>
<button id="c2" style="width:100%">Étape 2 : robot penché en AVANT</button>
<div class="h"><b>3.</b> Pose-le au sol, tiens-le droit du bout des doigts sans serrer (roues au sol), puis :</div>
<button id="c3" style="width:100%">Étape 3 : sens des roues (automatique)</button>
<div class="h"><b>4.</b> « Autoriser l'armement », relève-le doucement : il démarre tout seul. Lâche-le aussitôt.</div>
<div class="msg" id="cm"></div>
</details>
<div class="st"><div><b id="a">0</b><span>angle °</span></div><div><b id="v">0</b><span>vitesse m/s</span></div><div><b id="p">0</b><span>moteurs G / D</span></div><div><b id="x">0</b><span>position m</span></div></div>
<div class="card"><canvas id="c"></canvas></div>
<div class="card"><div class="h">Mode</div><div class="g" id="modes"></div>
<div class="h" style="margin-top:8px">Figures</div><div class="g" id="figs"></div></div>

<details open><summary>Réglage simple (sans PID)</summary>
<div class="h">5 = valeurs calculées pour ton robot (LQR).</div>
<div class="h">Regarde le robot, puis appuie sur ce que tu vois. Chaque appui corrige un peu. « Enregistrer » quand c'est bien.</div>
<div class="g2"><button data-y="0">Ça tremble / vibre</button><button data-y="1">Ça se balance lentement</button>
<button data-y="2">Ça tombe mollement</button><button data-y="3">Ça part en roulant</button>
<button data-y="4">Trop brutal pour revenir</button><button id="ar">Auto-réglage : OFF</button></div>
<div class="msg" id="rm"></div>
<label>Force de redressement : <b id="o_f"></b><input type="range" id="sf" min="3.5" max="8" step="0.5"></label>
<label>Anti-tremblement (amortissement) : <b id="o_d"></b><input type="range" id="sd" min="2.5" max="8" step="0.5"></label>
<label>Rester sur place : <b id="o_s"></b><input type="range" id="ss" min="0" max="10" step="0.5"></label>
<div class="g2" style="margin-top:6px"><button data-pre="1">Réglages prudents</button><button data-pre="0">Réglages d'origine</button></div>
</details>

<details><summary>Sens et calibrage</summary>
<div class="h">Auto-calibrage : robot AU SOL, désarmé, tenu droit du bout des doigts. Il bouge chaque roue un instant et trouve tout seul : quel moteur est à gauche, le sens de chaque moteur et de chaque encodeur. (Fais d'abord les étapes 1 et 2 du capteur.)</div>
<button id="auto" style="width:100%">Auto-calibrage des sens</button>
<div class="msg" id="am"></div>
<div class="h">Ou à la main (robot désarmé) :</div>
<div class="g" id="sens"></div>
<div class="h">Angle : + quand le robot penche en avant. Rotation : le cap (<b id="cap">0</b>°) monte en tournant à gauche.</div>
<button id="zero" style="width:100%;margin-top:6px">Calibrer le zéro (robot tenu bien droit)</button>
</details>

<details><summary>Test des moteurs et diagnostic (roues en l'air)</summary>
<div class="h"><b>Diagnostic automatique</b> : soulève le robot (roues en l'air, désarmé), appuie, attends 4 s. Il teste chaque roue, son encodeur et estime la batterie.</div>
<button id="diag" style="width:100%">Diagnostic : roues, encodeurs, batterie</button>
<div class="msg" id="dm"></div>
<div class="h">Maintiens un bouton appuyé : la roue tourne tant que tu appuies.</div>
<div class="g2"><button data-t="0,1">Gauche ▲ avant</button><button data-t="1,1">Droite ▲ avant</button>
<button data-t="0,-1">Gauche ▼ arrière</button><button data-t="1,-1">Droite ▼ arrière</button></div>
<label>Puissance du test : <b id="tpv">50</b> %<input type="range" id="tp" min="10" max="80" step="5" value="50"></label>
<div class="h">Encodeurs : gauche <b id="cg">0</b> · droit <b id="cd">0</b> (doivent MONTER quand la roue va en avant)</div></details>

<details><summary>Expert (LQR)</summary><div class="h">Valeurs calculées par LQR pour ton robot. Boucle de contrôle : <b id="lp">-</b> ms (doit rester près de 1).</div><div id="pid"></div></details>
<div class="g"><button id="save">Enregistrer</button><button id="reload">Recharger</button><button onclick="location.href='/update'">Mise à jour Wi-Fi</button></div>
<div class="h" style="text-align:center">Programme <b id="ver">?</b> · journal = 10 dernières secondes</div>
<a href="/log" download="journal-robot.csv" style="display:block;text-align:center;margin-top:8px;padding:12px;border-radius:12px;background:#2b3a55;color:#fff;text-decoration:none;font-weight:600">Télécharger le journal du dernier essai (à envoyer à Claude)</a>
</div></div>
<script>
{
const $=i=>document.getElementById(i),q=u=>fetch(u).catch(()=>{});
const MODES=["Normal","Douceur (verre)","Sport"];
const FIGS=["Tour 360°","Aller-retour","Carré","Danse","Slalom","Cercle","Huit","Toupie","Salut","Zigzag","Patrouille","Démo","Oui (hoche)","Non","Étoile","Valse","Moonwalk","Timide","Fleur","★ SPECTACLE ★"];
const SENS=[["mg","Moteur G"],["md","Moteur D"],["eg","Encodeur G"],["ed","Encodeur D"],["lacet","Rotation"],["xm","Côtés moteurs G↔D"],["xe","Côtés encodeurs G↔D"]];
const P=[["kp","Kp angle",0,200,1],["kd","Kd angle",0,8,0.05],["ki","Ki angle",0,200,1],["kv","Kv vitesse",0,45,0.5],["kx","Kx position",0,35,0.5],["kix","Mémoire position",0,20,0.5],["kc","Kc cap",0,10,0.1],["kcd","Kcd cap",0,3,0.05],["mortG","Démarrage roue gauche (PWM)",0,150,1],["mortD","Démarrage roue droite (PWM)",0,150,1],["mort","Zone morte en plus (les deux)",0,40,1],["fg","Filtre anti-vibration (Hz)",5,100,1],["tv","Fusion vitesse gyro/encodeurs (s)",0,1,0.01],["ks","Amortissement doux à faible puissance",0.2,1,0.05],["ta","Confiance accéléromètre (s)",0.3,4,0.1],["fv","Filtre vitesse anti-balancement (Hz)",0,10,0.5]];
const CUT=["","Coupé : il est tombé (plus de 65°)","Coupé : emballement (roues en l'air ? un sens inversé ?)","Coupé : capteur MPU perdu","Arrêté avec STOP","Coupé : il tournait sur lui-même → un moteur est à l'envers : fais l'étape 3 (Mise en route)","Un encodeur comptait à l'envers : CORRIGÉ et enregistré tout seul. Relance-le.","Les moteurs poussaient dans le mauvais sens : CORRIGÉ et enregistré tout seul. Relance-le.","Coupé : AUCUNE roue ne tourne alors que les moteurs poussent → batterie vide ou débranchée ? Lance le Diagnostic (roues en l'air).","Coupé : BLOQUÉ — il poussait fort sans que les roues bougent (mur ? tenu ? roue coincée ? fil du moteur ?)"];
$("modes").innerHTML=MODES.map((m,i)=>`<button data-m="${i}">${m}</button>`).join("");
$("figs").innerHTML=FIGS.map((m,i)=>`<button data-f="${i}">${m}</button>`).join("");
$("sens").innerHTML=SENS.map(s=>`<button data-s="${s[0]}">${s[1]} <span id="s_${s[0]}"></span></button>`).join("");
$("pid").innerHTML=P.map(p=>`<label>${p[1]} : <b id="o_${p[0]}"></b><input type="range" id="r_${p[0]}" min="${p[2]}" max="${p[3]}" step="${p[4]}"></label>`).join("");
let T={e:0,d:0,o:1},CFG={};
const msg=t=>{$("msg").textContent=t;clearTimeout(msg.t);msg.t=setTimeout(()=>$("msg").textContent="",5000);};
// reglage simple <-> PID
// 5 = valeurs calculees (LQR) ; 10 = le double ; 1 = un cinquieme
const r2=v=>Math.round(v*2)/2;
const f2kp=f=>Math.round(CFG.dkp*f/5),kp2f=k=>r2(k/CFG.dkp*5);
const d2kd=d=>+(CFG.dkd*d/5).toFixed(2),kd2d=k=>r2(k/CFG.dkd*5);
const s2kv=s=>+(CFG.dkv*s/5).toFixed(2),s2kx=s=>+(CFG.dkx*s/5).toFixed(2),kv2s=k=>r2(k/CFG.dkv*5);
function showCfg(c){CFG=c;
 P.forEach(p=>{$("r_"+p[0]).value=c[p[0]];$("o_"+p[0]).textContent=c[p[0]];});
 SENS.forEach(s=>$("s_"+s[0]).textContent=s[0][0]=="x"?(c[s[0]]>0?"(normal)":"(échangés)"):(c[s[0]]>0?"(+)":"(inversé)"));
 $("sf").value=kp2f(c.kp);$("o_f").textContent=$("sf").value;$("sd").value=kd2d(c.kd);$("o_d").textContent=$("sd").value;
 $("ss").value=kv2s(c.kv);$("o_s").textContent=$("ss").value;
 $("ar").textContent="Auto-réglage : "+(c.ar?"ON":"OFF");$("ar").classList.toggle("on",!!c.ar);
 $("rm").textContent=(c.kp<c.dkp*0.6||c.kd<c.dkd*0.5)?"⚠ Force ou amortissement très bas : le robot sera mou et tombera en roulant. Conseil : « Réglages d'origine ».":"";}
const J2=u=>fetch(u).then(r=>r.json()).then(showCfg).catch(()=>{});
function cfg(){J2("/cfg");}
cfg();
document.querySelectorAll("[data-m]").forEach(b=>b.onclick=()=>q("/m?n="+b.dataset.m));
document.querySelectorAll("[data-f]").forEach(b=>b.onclick=()=>{if(T.d!==1&&T.e!==2){msg("Relève d'abord le robot droit pour qu'il s'arme (ou passe en mode Roues)");return;}q("/f?n="+b.dataset.f);});
document.querySelectorAll("[data-c]").forEach(b=>b.onclick=()=>{q("/cond?n="+b.dataset.c);msg(b.dataset.c==="1"?"Mode Roues : le joystick fait tourner les roues":"Mode Équilibre : relève le robot droit, il démarre tout seul, lâche-le aussitôt");});
document.querySelectorAll("[data-s]").forEach(b=>b.onclick=()=>J2("/sens?n="+b.dataset.s));
document.querySelectorAll("[data-y]").forEach(b=>b.onclick=()=>{J2("/sym?n="+b.dataset.y);msg("Corrigé un peu. Observe, puis recommence si besoin.");});
document.querySelectorAll("[data-pre]").forEach(b=>b.onclick=()=>{J2("/pre?n="+b.dataset.pre);msg(b.dataset.pre==="1"?"Réglages prudents chargés":"Réglages d'origine chargés");});
$("ar").onclick=()=>J2("/autoreg?on="+(CFG.ar?0:1));
$("stop").onclick=()=>q("/s");
$("arm").onclick=()=>{q("/arm");msg("OK : relève le robot droit, il démarre tout seul en passant par la verticale. Lâche-le aussitôt.");};
$("save").onclick=()=>{q("/save");msg("Enregistré");};$("reload").onclick=cfg;
$("zero").onclick=()=>{q("/zero");msg("Zéro calibré. Couche puis relève le robot (ou « Autoriser l'armement »).");};
$("auto").onclick=()=>{if(T.d===1){msg("Passe d'abord en mode Équilibre, robot au sol");return;}q("/auto");};
$("diag").onclick=()=>{if(T.e===2){msg("Arrête d'abord le robot (STOP) et soulève-le");return;}q("/diag");};
$("c1").onclick=()=>q("/cal?e=1");$("c2").onclick=()=>q("/cal?e=2");
$("c3").onclick=()=>{if(T.d===1){q("/cond?n=0");}if(!T.co){msg("Fais d'abord les étapes 1 et 2");return;}q("/auto");};
P.forEach(p=>{const r=$("r_"+p[0]);r.addEventListener("input",()=>$("o_"+p[0]).textContent=r.value);r.addEventListener("change",()=>J2(`/p?${p[0]}=${r.value}`));});
$("sf").oninput=()=>$("o_f").textContent=$("sf").value;$("sf").onchange=()=>J2("/p?kp="+f2kp(+$("sf").value));
$("sd").oninput=()=>$("o_d").textContent=$("sd").value;$("sd").onchange=()=>J2("/p?kd="+d2kd(+$("sd").value));
$("ss").oninput=()=>$("o_s").textContent=$("ss").value;$("ss").onchange=()=>J2(`/p?kv=${s2kv(+$("ss").value)}&kx=${s2kx(+$("ss").value)}`);
$("tp").oninput=()=>$("tpv").textContent=$("tp").value;
// joystick
let jv=0,jr=0,act=false,test=null;const J=$("joy"),B=$("bal");
function mv(e){const r=J.getBoundingClientRect(),R=r.width/2-r.width*0.17;let dx=(e.clientX-r.left-r.width/2)/R,dy=(e.clientY-r.top-r.height/2)/R;
 const n=Math.hypot(dx,dy);if(n>1){dx/=n;dy/=n;}jv=-dy;jr=-dx;B.style.left=(33+dx*33)+"%";B.style.top=(33+dy*33)+"%";}
J.addEventListener("pointerdown",e=>{act=true;J.setPointerCapture(e.pointerId);mv(e);});
J.addEventListener("pointermove",e=>{if(act)mv(e);});
const fin=()=>{act=false;jv=jr=0;B.style.left="33%";B.style.top="33%";};
J.addEventListener("pointerup",fin);J.addEventListener("pointercancel",fin);
document.querySelectorAll("[data-t]").forEach(b=>{const[c,s]=b.dataset.t.split(",").map(Number);
 const on=e=>{e.preventDefault();test=[c,s];b.classList.add("on");},off=()=>{test=null;b.classList.remove("on");};
 b.addEventListener("pointerdown",on);["pointerup","pointerleave","pointercancel"].forEach(t=>b.addEventListener(t,off));});
// affichage
const C=$("c"),X=C.getContext("2d"),H=[];
function maj(t){T=t;
 $("a").textContent=t.a.toFixed(1);$("v").textContent=t.v.toFixed(2);$("p").textContent=Math.round(t.pg)+" / "+Math.round(t.pd);$("x").textContent=t.x.toFixed(2);
 $("cg").textContent=t.cg;if(t.jv!==undefined)$("jrx").textContent="Le robot reçoit : avance "+Math.round(t.jv*100)+" % · tourne "+Math.round(t.jr*100)+" % · anti-vibration "+(100-t.km)+" %";$("cd").textContent=t.cd;$("cap").textContent=Math.round(t.c);
 $("am").textContent=t.am||"";$("dm").textContent=t.dp>=0?"Diagnostic en cours... "+(t.dm||""):(t.dm||"");$("ver").textContent=t.ver||"?";$("rm").textContent=t.rm||"";$("cm").textContent=t.cm||"";$("lp").textContent=(t.lp/1000).toFixed(2);
 if(t.au>=0)$("cm").textContent="Étape 3 : "+(t.am||"");else if(t.am&&t.co&&!t.cm)$("cm").textContent=t.am;
 let txt="",col="#555";
 if(t.d===1){txt="Mode ROUES : le joystick pilote les roues";col="#1f5fbf";}
 else if(!t.o){txt="MPU absent : vérifie SDA 21 / SCL 22";col="#d63a3a";}
 if(maj.co===undefined){maj.co=t.co;$("mer").open=!t.co;}
 if(t.em){const w=(t.em&1?"GAUCHE ":"")+(t.em&2?"DROITE ":"");$("msg").textContent="⚠ Roue "+w+": elle ne tourne pas ou son encodeur ne compte rien (batterie ? fils du driver ? encodeur ?). STOP puis « Diagnostic » roues en l'air.";}
 else if(!t.co){txt="Fais d'abord la MISE EN ROUTE (étapes 1 et 2)";col="#c99d00";}
 else if(t.au>=0){txt="Auto-calibrage en cours...";col="#c99d00";}
 else if(t.e===2){txt="Armé : en équilibre"+(t.rs>=60?" · ⚠ moteurs presque à fond (batterie faible ?)":"");col=t.rs>=60?"#c96a00":"#2f9e5b";}
 else if(t.e===1){txt="Prêt : amène-le doucement à la verticale, il démarre tout seul, lâche-le aussitôt";col="#c99d00";}
 else if(t.k){txt=(CUT[t.rc]||"Désarmé")+" · couche puis relève-le (ou « Autoriser »)";col=t.rc===4?"#555":"#d63a3a";}
 else txt="Relève le robot droit : il démarrera tout seul (angle "+t.a.toFixed(1)+"°)";
 if(t.f>=0)txt+=" · "+FIGS[t.f];
 $("etat").textContent=txt;$("etat").style.background=col;
 $("prog").style.width=(t.e===1?Math.min(100,t.w*100):0)+"%";
 document.querySelectorAll("[data-m]").forEach(b=>b.classList.toggle("on",+b.dataset.m===t.m));
 document.querySelectorAll("[data-c]").forEach(b=>b.classList.toggle("on",+b.dataset.c===t.d));
 document.querySelectorAll("[data-f]").forEach(b=>b.classList.toggle("on",+b.dataset.f===t.f));
 if(CFG.ar!==t.ar){CFG.ar=t.ar;$("ar").textContent="Auto-réglage : "+(t.ar?"ON":"OFF");$("ar").classList.toggle("on",!!t.ar);}
 H.push(t.a);if(H.length>150)H.shift();
 C.width=C.clientWidth;C.height=C.clientHeight;X.strokeStyle="#313843";X.beginPath();X.moveTo(0,C.height/2);X.lineTo(C.width,C.height/2);X.stroke();
 X.strokeStyle="#f2c218";X.lineWidth=2;X.beginPath();H.forEach((a,i)=>{const px=i*C.width/149,py=C.height/2-a*C.height/30;i?X.lineTo(px,py):X.moveTo(px,py);});X.stroke();
}
let ar0=0;
function boucle(){
 const pw=Math.round($("tp").value*2.55);
 const u=test?`/mt?c=${test[0]}&p=${test[1]*pw}`:`/j?v=${jv.toFixed(2)}&r=${jr.toFixed(2)}`;
 const ctl=new AbortController(),to=setTimeout(()=>ctl.abort(),800);
 fetch(u,{signal:ctl.signal}).then(r=>r.json()).then(t=>{maj(t);if(++ar0%40===0&&t.ar)cfg();})
  .catch(()=>{$("etat").textContent="Pas de connexion au robot";$("etat").style.background="#555";})
  .finally(()=>{clearTimeout(to);setTimeout(boucle,60);});
}
boucle();
}
</script></body></html>)HTML";

// Page de mise a jour par Wi-Fi (OTA)
const char PAGE_OTA[] PROGMEM = R"HTML(<!DOCTYPE html><html lang="fr"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Mise à jour</title>
<style>body{margin:0;background:#14171c;color:#eef0f3;font:16px system-ui,sans-serif;padding:16px;max-width:560px;margin:auto}
h1{font-size:24px}.c{background:#1f242b;border-radius:12px;padding:14px;margin:12px 0}
input{font-size:16px;width:100%;margin:10px 0}button{width:100%;min-height:52px;border:0;border-radius:10px;background:#f2c218;color:#111;font-weight:700;font-size:18px}
#bar{height:14px;background:#313843;border-radius:7px;overflow:hidden;margin:12px 0}#in{height:100%;width:0;background:#2f9e5b}
#r{font-weight:700;min-height:24px}.h{color:#9aa3af;font-size:14px}a{color:#f2c218}</style></head><body>
<h1>Mise à jour du robot par Wi-Fi</h1>
<div class="c"><div class="h">1. Robot <b>désarmé et couché</b> (les moteurs sont coupés pendant la mise à jour).<br>
2. Choisis le fichier <b>3-robot-equilibre-OTA-wifi.bin</b> (pas le fichier 0x0).<br>3. Appuie sur Envoyer et attends : le robot redémarre tout seul.</div>
<input type="file" id="f" accept=".bin"><button id="go">Envoyer</button>
<div id="bar"><div id="in"></div></div><div id="r"></div></div>
<a href="/">← Retour au pilotage</a>
<script>
document.getElementById("go").onclick=()=>{const f=document.getElementById("f").files[0],r=document.getElementById("r");
 if(!f){r.textContent="Choisis d'abord le fichier .bin";return;}
 if(f.name.indexOf("0x0")>=0){r.textContent="Ce fichier est pour le câble USB. Prends le fichier OTA-wifi.";return;}
 const fd=new FormData();fd.append("firmware",f,f.name);const x=new XMLHttpRequest();
 x.upload.onprogress=e=>{if(e.lengthComputable)document.getElementById("in").style.width=(e.loaded/e.total*100)+"%";r.textContent="Envoi... "+Math.round(e.loaded/e.total*100)+" %";};
 x.onload=()=>{r.textContent=x.responseText;if(x.responseText.indexOf("OK")===0)setTimeout(()=>location.href="/",8000);};
 x.onerror=()=>{r.textContent="Connexion perdue. Si le robot redémarre, c'est bon : reconnecte-toi au Wi-Fi.";};
 x.open("POST","/update");x.send(fd);};
</script></body></html>)HTML";
