// Halaman web (HTML + JS). Diambil dari firmware lama; yang baru: kolom Lebar rampa, Tau KV, Filter laju,
// tombol 'Setpoint = sudut ini' dan 'Kalibrasi gyro', dan peringatan IMU hilang.
#pragma once
#include <Arduino.h>

const char HALAMAN[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>BalanceBot K4</title><style>
body{font-family:sans-serif;margin:0;padding:12px;background:#111;color:#eee;text-align:center;-webkit-user-select:none;user-select:none}
h3{margin:10px 0 6px}#st{font-size:19px;margin:6px 0}#ms{min-height:42px;color:#fc6;margin:6px auto;max-width:340px}
.g{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;max-width:340px;margin:8px auto}
button,a.k{font-size:19px;padding:16px 0;border:0;border-radius:10px;background:#2a6;color:#fff;touch-action:none;text-decoration:none;display:block}
.x{background:#444}.r{background:#c33}.o{background:#d80}button.s{font-size:15px;padding:8px 10px}
.t{display:grid;grid-template-columns:90px 1fr 60px;gap:6px;max-width:340px;margin:6px auto;align-items:center;text-align:left}
input{font-size:16px;padding:6px;width:100%;box-sizing:border-box}
canvas{background:#000;border-radius:8px;max-width:100%}
#sr{background:#000;color:#9e9;font:11px monospace;text-align:left;height:240px;overflow:auto;white-space:pre;max-width:340px;margin:6px auto;padding:6px;border-radius:8px;-webkit-user-select:text;user-select:text}
.w{max-width:340px;margin:8px auto;display:grid;grid-template-columns:1fr 1fr;gap:8px}
</style></head><body>
<h3>BalanceBot Kelompok 4</h3>
<div id="st">menghubungkan...</div>
<canvas id="cv" width="340" height="170"></canvas>
<div id="ms"></div>
<div class="w"><button class="o" id="bt" onclick="mulai()">Mulai percobaan</button><button class="x" id="ba" onclick="tAuto()">Auto: OFF</button></div>
<div class="w"><a class="k x" href="/log" download="log_percobaan.csv">Unduh log</a><button class="x" onclick="fetch('/save').then(function(){msg('Tersimpan di ESP32')})">Simpan</button></div>
<div class="w"><button class="x" onclick="c('e',1)">Setpoint = sudut ini</button><button class="x" onclick="c('c',1)">Kalibrasi gyro</button></div>
<div class="g"><button class="x" onclick="c('m',1)">Motor ON</button><span></span><button class="r" onclick="c('m',0)">Motor OFF</button></div>
<div class="g">
<span></span><button data-f="1" data-t="0">&#9650;</button><span></span>
<button data-f="0" data-t="-1">&#9664;</button><button class="r" onclick="c('m',0)">STOP</button><button data-f="0" data-t="1">&#9654;</button>
<span></span><button data-f="-1" data-t="0">&#9660;</button><span></span></div>
<h3>Tuning</h3><div id="tn"></div>
<h3>Serial</h3><div id="sr"></div>
<div class="t"><span>Perintah</span><input id="ki" placeholder="mis. p25, d0.5, ?"><button class="s x" onclick="kirimK()">Kirim</button></div>
<script>
var L={p:'KP',i:'KI',d:'KD',s:'Setpoint',z:'Deadzone',n:'Lebar rampa',v:'KV',y:'Tau KV (s)',f:'Filter laju',j:'Sudut maju',b:'PWM belok'},f=0,t=0,isi=false;
var h='';for(var k in L)h+='<div class="t"><span>'+L[k]+'</span><input id="i'+k+'" inputmode="decimal"><button class="s x" onclick="c(\''+k+'\',document.getElementById(\'i'+k+'\').value)">Set</button></div>';
document.getElementById('tn').innerHTML=h;
function msg(s){document.getElementById('ms').textContent=s}
function c(k,v){return fetch('/c?k='+k+'&v='+v).then(function(){isi=false})}
function tekan(e){e.preventDefault();f=+this.dataset.f;t=+this.dataset.t}
function lepas(e){e.preventDefault();f=0;t=0;fetch('/d?f=0&t=0')}
document.querySelectorAll('button[data-f]').forEach(function(b){
b.addEventListener('pointerdown',tekan);b.addEventListener('pointerup',lepas);
b.addEventListener('pointerleave',lepas);b.addEventListener('pointercancel',lepas)});
setInterval(function(){if(f||t)fetch('/d?f='+f+'&t='+t)},150);

var cv=document.getElementById('cv'),cx=cv.getContext('2d'),la=[],lw=[],beku=false;
function gambar(a,w){var W=cv.width,H=cv.height,n=a.length,i;cx.clearRect(0,0,W,H);
cx.strokeStyle='#333';cx.beginPath();cx.moveTo(0,H/2);cx.lineTo(W,H/2);cx.stroke();
if(n<2)return;
cx.strokeStyle='#375';cx.beginPath();for(i=0;i<n;i++){var y=H/2-w[i]/255*(H/2-4);i?cx.lineTo(i*W/(n-1),y):cx.moveTo(0,y)}cx.stroke();
cx.strokeStyle='#fd4';cx.lineWidth=2;cx.beginPath();for(i=0;i<n;i++){var y2=H/2-Math.max(-15,Math.min(15,a[i]))/15*(H/2-4);i?cx.lineTo(i*W/(n-1),y2):cx.moveTo(0,y2)}cx.stroke();cx.lineWidth=1;
cx.fillStyle='#888';cx.font='11px sans-serif';cx.fillText('sudut +-15 (kuning)  pwm +-255 (hijau)',6,12)}

var P=['p','d','i','v'],ST={p:2,d:0.1,i:2,v:0.005},LO={p:2,d:0,i:0,v:0},HI={p:60,d:3,i:60,v:0.08};
var auto=false,best=null,bestCost=1e9,cur=null,idx=0,fase=0,acc=[],lastId=-1,J=null;
function bulat(k,x){return k=='v'?Math.round(x*1000)/1000:Math.round(x*100)/100}
function tAuto(){auto=!auto;document.getElementById('ba').textContent='Auto: '+(auto?'ON':'OFF');
document.getElementById('ba').className=auto?'o':'x';
if(auto&&J){cur={p:J.p,d:J.d,i:J.i,v:J.v};best=null;bestCost=1e9;idx=0;fase=0;acc=[];
msg('Auto ON. Tegakkan robot lalu tekan Mulai percobaan (2x untuk nilai awal).')}else msg('Auto OFF')}
function mulai(){beku=false;fetch('/x').then(function(r){return r.text()}).then(function(s){
msg(s=='ok'?'Percobaan berjalan...':'Belum tegak. Tegakkan robot dekat setpoint dulu.')})}
function coba(k,x){x=bulat(k,Math.max(LO[k],Math.min(HI[k],x)));if(x==best[k])return false;cur[k]=x;c(k,x);return true}
function lanjut(){for(var n=0;n<8;n++){idx=(idx+1)%4;var k=P[idx];
if(coba(k,best[k]+ST[k])){fase=1;return k}if(coba(k,best[k]-ST[k])){fase=2;return k}}return null}
function langkah(m){var k=P[idx],nx;
if(fase==0){bestCost=m;best={p:cur.p,d:cur.d,i:cur.i,v:cur.v};idx=-1;nx=lanjut()}
else if(m<bestCost){bestCost=m;best[k]=cur[k];ST[k]*=1.2;nx=lanjut()}
else if(fase==1&&coba(k,best[k]-ST[k])){fase=2;nx=k}
else{cur[k]=best[k];c(k,best[k]);ST[k]*=0.6;nx=lanjut()}
msg('Terbaik: skor '+bestCost.toFixed(1)+' (KP '+best.p+', KD '+best.d+', KI '+best.i+', KV '+best.v+'). Sekarang mencoba '+(nx?L[nx]+' = '+cur[nx]:'-')+'. Tegakkan lalu Mulai.')}
function selesai(j){var skor=(8-j.dur)*10+j.rms+j.jk/2000;
var s='Percobaan: '+(j.fell?'JATUH':'bertahan')+' '+j.dur.toFixed(1)+' s, goyang '+j.rms.toFixed(2)+' derajat, skor '+skor.toFixed(1);
fetch('/log').then(function(r){return r.text()}).then(function(tx){var a=[],w=[];tx.split('\n').slice(1).forEach(function(b){var q=b.split(',');if(q.length>=8){a.push(+q[1]);w.push(+q[7])}});
beku=true;gambar(a,w)});
if(!auto){msg(s);return}
acc.push(skor);if(acc.length<2){msg(s+'. Ulangi sekali lagi dengan nilai yang sama.');return}
var m=(acc[0]+acc[1])/2;acc=[];langkah(m)}

setInterval(function(){fetch('/s').then(function(r){return r.json()}).then(function(j){J=j;
document.getElementById('st').textContent='sudut '+j.a.toFixed(1)+'  |  pwm '+j.w+'  |  motor '+(j.m?'ON':'OFF')+(j.q?'':'  |  IMU HILANG');
if(!isi){for(var k in L)document.getElementById('i'+k).value=j[k];isi=true}
la.push(j.a-j.s);lw.push(j.w);if(la.length>120){la.shift();lw.shift()}
if(!beku)gambar(la,lw);
if(lastId<0)lastId=j.id;else if(j.id!=lastId&&!j.tr){lastId=j.id;selesai(j)}
}).catch(function(){document.getElementById('st').textContent='terputus'})},250);

var kc=0,sr=document.getElementById('sr');
function kirimK(){var i=document.getElementById('ki');if(!i.value)return;fetch('/k?c='+encodeURIComponent(i.value)).then(function(){isi=false});i.value=''}
document.getElementById('ki').addEventListener('keydown',function(e){if(e.key=='Enter')kirimK()});
setInterval(function(){fetch('/serial?dari='+kc).then(function(r){return r.text()}).then(function(t){
var p=t.indexOf('\n');kc=+t.slice(0,p);var s=t.slice(p+1);if(!s)return;
var bawah=sr.scrollTop+sr.clientHeight>=sr.scrollHeight-8;sr.textContent+=s;
if(sr.textContent.length>20000)sr.textContent=sr.textContent.slice(-15000);
if(bawah)sr.scrollTop=sr.scrollHeight}).catch(function(){})},500);
</script></body></html>)HTML";
