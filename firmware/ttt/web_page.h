// Tic-tac-toe robot - the board's own web page (served at http://192.168.4.1/, no external resources).
// Copyright (c) 2026 Hawkridge. MIT licence, see firmware/LICENSE.
#pragma once

static const char WEB_PAGE[] = R"HTML(<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Tic-tac-toe robot</title>
<style>
body{font-family:sans-serif;margin:0;padding:10px;background:#f4f4f4;color:#222;max-width:460px}
h1{font-size:20px;margin:4px 0 8px}
#st{font-size:14px;margin:6px 0;min-height:36px}
#rp{font-size:13px;color:#555;min-height:18px}
#bd{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;width:270px;margin:8px 0}
#bd button{height:84px;font-size:44px;font-weight:bold;background:#fff;border:2px solid #333;border-radius:6px}
#bd button.win{background:#bfe8bf}
.row{display:flex;flex-wrap:wrap;gap:6px;margin:6px 0;align-items:center}
button{font-size:15px;padding:8px 12px;border-radius:6px;border:1px solid #888;background:#fff}
#stop{background:#d22;color:#fff;font-weight:bold;font-size:18px;border:none;padding:10px 22px}
details{background:#fff;border:1px solid #ccc;border-radius:6px;padding:6px 8px;margin:8px 0}
summary{font-weight:bold;cursor:pointer}
input[type=number]{width:76px;font-size:15px}
.note{font-size:12px;color:#666}
</style></head><body>
<h1>Tic-tac-toe robot</h1>
<div id="st">connecting...</div>
<div id="bd"></div>
<div class="row"><button id="new">New card</button><button id="first">Robot starts</button><button id="stop">STOP</button></div>
<div class="row"><label><input type="checkbox" id="dh"> robot draws my mark</label>
<label>level <select id="diff"><option value="perfect">perfect</option><option value="easy">easy</option></select></label></div>
<div id="rp"></div>
<details id="tst"><summary>Test and settings</summary>
<div class="row">Pen: <button data-pen="up">up</button><button data-pen="down">down</button><button id="park">park</button></div>
<div class="row">pen_up_us <button data-adj="pen_up_us" data-d="-5">-5</button><input type="number" id="pen_up_us"><button data-adj="pen_up_us" data-d="5">+5</button><button data-save="pen_up_us">save</button></div>
<div class="row">pen_down_us <button data-adj="pen_down_us" data-d="-5">-5</button><input type="number" id="pen_down_us"><button data-adj="pen_down_us" data-d="5">+5</button><button data-save="pen_down_us">save</button></div>
<div class="note">Pen up must raise the collar at least 5 mm. Pen down: the collar sits free above the head (gap 2-4 mm).</div>
<div class="row">Servo <select id="sv"><option>sh</option><option>el</option><option>pen</option></select>
<input type="number" id="svus" value="1500" min="500" max="2500"><button id="ustest">hold 2 s</button><button id="centre">all at 1500 (horns)</button></div>
<div class="row">draw_speed <input type="number" id="draw_speed"><button data-save="draw_speed">save</button>
travel_speed <input type="number" id="travel_speed"><button data-save="travel_speed">save</button></div>
<div class="row"><button id="grid">draw grid only</button><button id="square">60 mm square</button></div>
</details>
<details id="calp"><summary>Calibrate</summary>
<div class="note">Remove the card. Start, then for marks 1, 2 and 3: go to the mark, jog until the pen tip is on the cross, capture. Then fit and save.</div>
<div class="row"><button id="cstart">start</button>mark <select id="cm"><option>1</option><option>2</option><option>3</option></select><button id="cgo">go to mark</button><button id="ccap">capture</button></div>
<div class="row">shoulder <button data-j="1" data-d="-10">-10</button><button data-j="1" data-d="-1">-1</button><button data-j="1" data-d="1">+1</button><button data-j="1" data-d="10">+10</button></div>
<div class="row">elbow <button data-j="2" data-d="-10">-10</button><button data-j="2" data-d="-1">-1</button><button data-j="2" data-d="1">+1</button><button data-j="2" data-d="10">+10</button></div>
<div class="row"><button id="cfit">fit</button><button id="csave">save</button><button id="cend">end</button></div>
<div id="cst" class="note"></div>
</details>
<script>
var tok=0,last=null,busy=false;
function $(i){return document.getElementById(i)}
function q(o){var s=[];for(var k in o)s.push(k+'='+encodeURIComponent(o[k]));return s.join('&')}
function show(j){
 last=j;
 if(j.reply)$('rp').textContent=j.reply;
 if(j.reply&&j.reply.indexOf('ERR client')==0)$('rp').textContent='Another page took over this robot. Reload to take it back.';
 var r=(j.robot=='X')?'X':'O',me=(r=='X')?'O':'X';
 var t='State '+j.state+' | you play '+me+' | servo rail '+(j.vservo/1000).toFixed(2)+' V'+(j.power?'':' (switch on the 5 V adapter)')+' | '+(j.calibrated?'calibrated':'not calibrated');
 if(j.result)t+=' | '+(j.result=='robot'?'robot wins':j.result=='draw'?'draw':'you win');
 $('st').textContent=t;
 var w=[];var L=[[0,1,2],[3,4,5],[6,7,8],[0,3,6],[1,4,7],[2,5,8],[0,4,8],[2,4,6]];if(j.win>=0)w=L[j.win];
 for(var i=0;i<9;i++){var b=$('c'+i),c=j.board.charAt(i);b.textContent=c=='.'?'':c;b.className=w.indexOf(i)>=0?'win':''}
 $('dh').checked=j.set.draw_human==1;$('diff').value=j.set.difficulty;
 ['pen_up_us','pen_down_us','draw_speed','travel_speed'].forEach(function(k){var e=$(k);if(document.activeElement!==e&&!e.dataset.dirty)e.value=j.set[k]});
 $('cst').textContent=j.cal.on?('calibrating: mark '+(j.cal.mark>0?j.cal.mark:'-')+', captured '+['','1','2','1+2','3','1+3','2+3','1+2+3'][j.cal.cap]+(j.cal.why?' | '+j.cal.why:'')):'';
}
function call(path,o,cb){
 var x=new XMLHttpRequest();o=o||{};if(path!='/api/stop'&&path!='/api/hello')o.t=tok;
 x.open(path=='/api/state'?'GET':'POST',path+'?'+q(o));x.timeout=3000;
 x.onload=function(){try{var j=JSON.parse(x.responseText);if(path=='/api/hello')tok=j.k;show(j);if(cb)cb(j)}catch(e){}};
 x.send();
}
var bd=$('bd');for(var i=0;i<9;i++){var b=document.createElement('button');b.id='c'+i;(function(n){b.onclick=function(){call('/api/move',{cell:n})}})(i);bd.appendChild(b)}
$('new').onclick=function(){call('/api/new')};
$('first').onclick=function(){call('/api/first')};
$('stop').onclick=function(){call('/api/stop')};
$('park').onclick=function(){call('/api/park')};
$('grid').onclick=function(){call('/api/grid')};
$('square').onclick=function(){call('/api/square')};
$('centre').onclick=function(){call('/api/centre')};
$('dh').onchange=function(){call('/api/set',{draw_human:$('dh').checked?1:0})};
$('diff').onchange=function(){call('/api/set',{difficulty:$('diff').value})};
$('ustest').onclick=function(){call('/api/us',{servo:$('sv').value,us:$('svus').value})};
document.querySelectorAll('[data-pen]').forEach(function(b){b.onclick=function(){call('/api/pen',{pos:b.dataset.pen})}});
document.querySelectorAll('[data-adj]').forEach(function(b){b.onclick=function(){var e=$(b.dataset.adj);e.value=(+e.value)+(+b.dataset.d);var o={};o[b.dataset.adj]=e.value;call('/api/set',o)}});
document.querySelectorAll('[data-save]').forEach(function(b){b.onclick=function(){var k=b.dataset.save,o={};o[k]=$(k).value;delete $(k).dataset.dirty;call('/api/set',o)}});
['pen_up_us','pen_down_us','draw_speed','travel_speed'].forEach(function(k){$(k).oninput=function(){$(k).dataset.dirty=1}});
document.querySelectorAll('[data-j]').forEach(function(b){b.onclick=function(){call('/api/jog',{j:b.dataset.j,d:b.dataset.d})}});
$('cstart').onclick=function(){call('/api/cal/start')};
$('cgo').onclick=function(){call('/api/cal/goto',{m:$('cm').value})};
$('ccap').onclick=function(){call('/api/cal/capture',{m:$('cm').value})};
$('cfit').onclick=function(){call('/api/cal/fit')};
$('csave').onclick=function(){call('/api/cal/save')};
$('cend').onclick=function(){call('/api/cal/end')};
call('/api/hello',{},function(){setInterval(function(){if(!busy){busy=true;var x=new XMLHttpRequest();x.open('GET','/api/state');x.timeout=2000;x.onloadend=function(){busy=false};x.onload=function(){try{var j=JSON.parse(x.responseText);j.reply='';show(j)}catch(e){}};x.send()}},500)});
</script></body></html>)HTML";
