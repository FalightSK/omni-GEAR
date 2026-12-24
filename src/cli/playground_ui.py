"""Local simulation console with observation replay. No external assets."""
HTML = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>omni-GEAR · Simulator</title>
<style>
*{box-sizing:border-box} [hidden]{display:none!important}
:root{color-scheme:dark;--bg:#101316;--panel:#191d22;--line:#333a40;--dim:#aab4bf;--mint:#83edc6}
body{margin:0;background:var(--bg);color:#f1f4f7;font:14px/1.45 system-ui,sans-serif}
header,.row,.bar,nav,footer{display:flex;align-items:center;gap:10px}
header{border-bottom:1px solid var(--line);height:66px;padding:0 3vw}
header strong{letter-spacing:-.8px;font-size:21px}header svg{width:30px;color:var(--mint)}
header span{border-left:1px solid var(--line);margin-left:8px;padding-left:16px;color:var(--dim)}
#phase{margin-left:auto;background:#1d332e;color:var(--mint);padding:5px 14px;border-radius:20px}
main{display:grid;grid-template-columns:320px minmax(0,1fr);gap:20px;
max-width:1640px;margin:auto;padding:22px 3vw}
aside,.card{background:var(--panel);border:1px solid var(--line);border-radius:16px;overflow:hidden}
aside{align-self:start;padding:19px}section{min-width:0}h2{margin:0;font-size:16px;letter-spacing:-.2px}
label,small,summary{display:block;color:var(--dim);font-size:13px}label,summary{margin:13px 0 5px}
small{margin-top:6px}button,input,select,textarea{font:inherit;color:inherit;min-width:0;background:#111519;
padding:10px;border:1px solid #414951;border-radius:8px;width:100%;accent-color:var(--mint)}
textarea{resize:vertical}button,summary,select{cursor:pointer}button{font-weight:600;background:#252b32}
button:disabled{opacity:.45;cursor:default}button:enabled:hover{border-color:var(--mint)}
:focus-visible{outline:2px solid var(--mint);outline-offset:2px}
.row>*{flex:1;min-width:0}.row{margin-top:10px}hr{border:none;border-top:1px solid var(--line);margin:18px 0}
#run{background:var(--mint);color:#10251d}#stop{color:#ffaca0;border-color:#935749}
#msg,#error{color:#ffb095}p{margin:8px 0;overflow-wrap:anywhere}
.bar,footer{padding:14px 18px;flex-wrap:wrap;justify-content:space-between}
.bar small,footer small{margin:0}#camera{width:auto;max-width:55%;padding:7px}
#stage{display:grid;place-items:center;position:relative;background-color:#0c1013;
background-image:radial-gradient(#283136 1px,transparent 1px);background-size:20px 20px;
height:clamp(310px,51vh,700px);overflow:hidden}
#feed{width:100%;height:100%;position:absolute;object-fit:contain}
#empty{text-align:center;padding:28px;max-width:400px;color:var(--dim)}
#empty svg{width:72px;margin:0 auto 14px;display:block;color:#85b0a6}
#empty strong{font-size:20px;color:white}#badge{position:absolute;top:14px;left:14px;background:#101519db;
border:1px solid #435057;border-radius:6px;padding:5px 10px;font:12px monospace}
#goal{padding:0 18px 14px;margin:0;color:#d2dbe3}
#timeline{padding:12px 18px 0;display:flex;align-items:center;gap:14px}#timeline button{width:90px}
#timeline input{padding:0;flex:1}#frameNo,#meta,time{font:12px monospace;color:var(--dim)}
#outcome{padding:12px 18px;background:#232e32;color:#d6ede5}
#outcome[data-warn=true]{background:#342b21;color:#ffcf94}
.metrics{display:grid;grid-template-columns:repeat(4,1fr);border-bottom:1px solid var(--line)}
.metrics div{padding:12px 18px}.metrics strong{display:block;font-size:18px;font-variant-numeric:tabular-nums}
.metrics small{margin:0 0 2px}.log{margin-top:16px}ol{list-style:none;margin:0;padding:0 18px 12px;
max-height:175px;overflow:auto}li{display:flex;gap:12px;padding:6px 0;color:#c5d0db;overflow-wrap:anywhere}
li:first-child{color:var(--mint)}time{min-width:54px;padding-top:3px}
#status{color:var(--mint);max-width:70%;overflow-wrap:anywhere}
#suite{margin-bottom:8px}#task{margin-top:8px}#name{color:#dce5ed}
@media(max-width:900px){main{grid-template-columns:270px minmax(0,1fr);gap:12px;padding:14px}
.metrics div{padding:10px}.metrics strong{font-size:15px}}
@media(max-width:730px){main{display:flex;flex-direction:column}aside,section{width:100%}
header span{display:none}#stage{height:42vh}.metrics{grid-template-columns:1fr 1fr}
body.monitor section{order:-1}body.monitor #controls{display:none}}
</style></head><body>
<header><svg viewBox="0 0 32 32" fill="none" stroke="currentColor" stroke-width="3" aria-hidden="true">
<path d="M4 23V10L16 3l12 7v13l-12 6zM4 10l12 7 12-7M16 17v12"/></svg>
<strong>omni-GEAR</strong><span>Simulation playground</span><b id="phase">Connecting</b></header>
<main><aside><div id="controls"><h2>Scene</h2>
<label for="env">Robot environment</label><select id="env"><option value="libero">LIBERO</option>
<option value="t701">reBot T701-HT</option></select>
<label for="search">Find a task</label><select id="suite" aria-label="Task suite"></select>
<input type="search" id="search" placeholder="Search by name or ID">
<select id="task" aria-label="Matching tasks"></select><small id="name"></small>
<details><summary id="layout">Random layout</summary>
<div class="row"><label>State index<input id="idx" type="number" min="0" placeholder="Random"></label>
<label>Seed<input id="seed" type="number" min="0" max="2147483647" placeholder="Random"></label></div>
<small id="range"></small></details>
<label id="motor" hidden>Joint tracking<select id="tracking">
<option value="default">Standard</option><option value="experimental">Limit-aware (experimental)</option>
</select></label>
<div class="row"><button id="preview">Preview</button><button id="random">Shuffle layout</button></div>
<small>Preview resets the scene for free. Shuffle chooses a new seed and state.</small><hr></div>
<h2>Command</h2><label for="model">Model</label><select id="model">
<option value="gpt-6.1-sol">SOL 6.1</option><option value="gpt-6-luna">Luna 6</option></select>
<label for="prompt">Custom instruction (optional)</label>
<textarea id="prompt" rows="3" maxlength="1500" placeholder="Leave blank to use the task goal"></textarea>
<small id="note"></small>
<div class="row"><button id="run" disabled>Run with model</button>
<button id="stop" hidden>Stop</button></div><small id="cost"></small>
<p id="error" role="alert"></p><p id="msg" role="alert"></p></aside>
<section><div class="card"><div class="bar"><h2 id="title">Camera preview</h2>
<select id="camera" aria-label="Camera" hidden></select></div>
<div id="stage"><div id="empty"><svg viewBox="0 0 64 64" fill="none" stroke="currentColor"
stroke-width="2" aria-hidden="true"><path d="M5 20V6h14m26 0h14v14m0 24v14H45M19 58H5V44"/>
<path d="M16 23l16-9 16 9v18l-16 9-16-9zM16 23l16 9 16-9M32 32v18"/></svg>
<strong id="emptyTitle">Choose a scene</strong><p id="hint"></p></div>
<img id="feed" alt="Simulator camera" hidden><span id="badge" hidden></span></div>
<div id="timeline" hidden><button id="play">Replay</button>
<input id="scrub" type="range" min="0" aria-label="Recorded observation"><span id="frameNo"></span></div>
<footer><b id="mode"></b><span id="meta"></span></footer><p id="goal"></p>
<div id="outcome" role="status" hidden></div></div>
<div class="card log"><div class="metrics">
<div><small>Actions</small><strong id="actions">—</strong></div>
<div><small>Tokens</small><strong id="tokens">—</strong></div>
<div><small>Model turns</small><strong id="turns">—</strong></div>
<div><small>Elapsed</small><strong id="elapsed">—</strong></div></div>
<div class="bar"><h2>Activity</h2><small id="status"></small></div>
<ol id="events"></ol></div></section></main>
<script>
const $=id=>document.getElementById(id),viewer='http://127.0.0.1:'+(Number(location.port)+1);
let tasks={},state={},busy=false,online=false,version=0,display='',source='',timer=0,logKey='';
const names={agentview:'Front',birdview:'Overhead',robot0_eye_in_hand:'Wrist 1',robot1_eye_in_hand:'Wrist 2'};
const text=(id,value)=>$(id).textContent=value;
const pretty=value=>String(value||'').replaceAll('_',' ');
function options(id,items){
 $(id).replaceChildren(...items.map(([key,label])=>new Option(label,key)))
}
function choose(){
 const t=tasks[$('task').value];
 text('name',t?t.label:'No matches. Try a different search.');
 $('idx').max=(t?.count||1)-1;
 text('range',t?'State 0–'+(t.count-1)+'. Leave either field empty to randomize it.':'');
 $('idx').value=$('seed').value='';
 render()
}
function filter(){
 const q=$('search').value.toLowerCase().trim().split(/\s+/);
 const items=Object.entries(tasks).filter(([k,t])=>t.env===$('env').value&&
 (!$('suite').value||k.startsWith($('suite').value+'/'))&&
 q.every(word=>(k+' '+t.label).toLowerCase().includes(word)));
 const old=$('task').value;
 options('task',items.map(([k,t])=>[k,t.env==='libero'?k+' · '+t.label:t.label]));
 if(items.some(([k])=>k===old))$('task').value=old;
 choose()
}
function environment(){
 const libero=$('env').value==='libero';
 $('motor').hidden=libero;
 if(libero)$('tracking').value='default';
 $('suite').hidden=!libero;
 const suites=new Set(Object.keys(tasks).filter(k=>tasks[k].env==='libero').map(k=>k.split('/')[0]));
 options('suite',[['','All LIBERO suites'],...(libero?[...suites].map(k=>[k,pretty(k)]):[])]);
 $('search').value='';filter()
}
function pause(){clearInterval(timer);timer=0;text('play','Replay')}
function frame(){
 const s=state.scene,cam=Number($('camera').value),name=s.cameras[cam],i=Number($('scrub').value);
 const live=state.phase==='running',n=state.frames;
 const url=live?viewer+'/video/'+encodeURIComponent(name):n?'/frame/'+state.run+'/'+i+'/'+cam:
 '/scene/'+s.id+'/'+cam;
 if(source!==url){
   source=url;$('feed').hidden=!live;$('empty').hidden=false;
   text('emptyTitle',live?'Connecting camera…':'Loading camera…');text('hint','');
   $('feed').src=url
 }
 text('frameNo',(i+1)+' / '+n);
 text('badge',live?'LIVE':n?(i===n-1?'LAST OBSERVATION':'REPLAY'):'PREVIEW')
}
$('feed').onload=()=>{
 if(!source)return;
 $('empty').hidden=true;$('feed').hidden=false;$('badge').hidden=false
};
$('feed').onerror=()=>{
 if(!source)return;
 $('feed').hidden=true;source='';$('badge').hidden=true;
 text('emptyTitle',state.phase==='running'?'Starting camera…':'Frame unavailable');
 text('hint','Retrying automatically')
};
$('play').onclick=()=>{
 if(timer)return pause();
 if(+$('scrub').value===state.frames-1)$('scrub').value=0;
 frame();text('play','Pause');
 timer=setInterval(()=>{
   if(+$('scrub').value>=state.frames-1)return pause();
   $('scrub').stepUp();frame()
 },230)
};
$('scrub').oninput=()=>{pause();frame()};$('camera').onchange=frame;
function activity(visible){
 const events=visible?state.events||[]:[],last=events.at(-1),r=visible?state.result:null;
 const key=(visible?state.run:'')+'-'+last?.seq+'-'+state.phase;
 if(logKey===key)return;
 logKey=key;
 text('actions',r?.actions??(last?state.actions:'—'));
 text('tokens',(r?.tokens??last?.tokens)?.toLocaleString()??'—');
 text('turns',last?.turn??'—');text('elapsed',last?last.elapsed.toFixed(1)+' s':'—');
 text('status',last?pretty(last.type):'No events yet');
 $('events').replaceChildren(...events.slice().reverse().map(e=>{
   const li=document.createElement('li'),time=document.createElement('time');
   const detail=document.createElement('span');
   time.textContent=e.elapsed.toFixed(1)+'s';detail.textContent=e.detail;
   li.append(time,detail);return li
 }))
}
function render(){
 const s=state.scene,p=state.phase,run=p==='running',work=run||p==='loading';
 const k=$('task').value,valid=!!tasks[k]&&$('idx').validity.valid&&$('seed').validity.valid;
 const match=valid&&s?.task===k&&s.cameras&&!!s.tracking===($('tracking').value==='experimental')&&
   ['seed','idx'].every(id=>
   !$(id).value||Number($(id).value)===s[id==='idx'?'index':id]);
 const locked=work||busy||!online;
 document.body.classList.toggle('monitor',work);
 text('phase',!online?'Disconnected':({idle:'Ready',loading:'Rendering',ready:'Preview ready',
 running:'Running',finished:'Finished',stopped:'Stopped',error:'Error'})[p]);
 for(const id of ['env','suite','search','task','seed','idx','prompt','model','tracking'])
   $(id).disabled=locked;
 $('preview').disabled=locked||!valid;$('random').disabled=locked||!tasks[k];
 $('run').hidden=work;$('run').disabled=locked||!match||!state.connected;
 text('preview',match?'Reset layout':'Preview');
 $('stop').hidden=!work;$('stop').disabled=busy||!online;
 text('run',state.run&&match?'Continue scene':'Run with model');
 text('layout',$('idx').value||$('seed').value?'Layout settings':'Layout settings · random');
 text('cost','Paid run · 75k tokens · 180 s · '+(k==='t701_box_on_box'?50:40)+' actions');
 text('note',match&&!state.connected&&!work?'Recording only. Reset layout to start a new session.':
 (state.run&&match?'Keeps the scene. Custom commands include the last request for context. ':'')+
 ($('prompt').value.trim()?'Custom goals are unverified. The original task can still end the run.':
 'Uses the original task goal.'));
 text('msg',state.error||(!online?'Reconnecting to local server…':!valid&&tasks[k]?
 'Use whole numbers within the layout limits.':''));
 const key=match?s.id+'-'+state.run+'-'+p+'-'+state.frames:'';
 if(display!==key){
   display=key;pause();source='';$('feed').removeAttribute('src');
   $('feed').hidden=$('badge').hidden=true;$('empty').hidden=false;
   if(match){
     const old=$('camera').value;
     options('camera',s.cameras.map((n,i)=>[i,names[n]||pretty(n)]));
     if(old&&Number(old)<s.cameras.length)$('camera').value=old;
     $('scrub').max=Math.max(0,state.frames-1);$('scrub').value=$('scrub').max
   }
 }
 $('camera').hidden=!match;$('timeline').hidden=!match||state.frames<2;
 text('title',run?'Live cameras':match&&state.frames?'Recorded observations':'Camera preview');
 text('mode',match?k:'');text('meta',match?'State '+s.index+' · Seed '+s.seed:'');
 text('goal',match?(state.custom?'Custom command · '+(state.instruction||'Unverified'):
 'Task goal · '+s.instruction):'');
 if(match)frame();
 else{
   text('emptyTitle',p==='loading'?'Rendering your layout…':'Preview a layout');
   text('hint',p==='loading'?'Starting the simulator. No model tokens are used.':
    'Choose a task, then preview its cameras before starting a run.')
 }
 const r=state.result;
 $('outcome').hidden=!match||(!r&&p!=='stopped');
 if(match&&r){
   $('outcome').dataset.warn=String(state.custom||!r.native);
   const label=state.custom?'Custom goal unverified':r.native?'Native goal reached':'Native goal not reached';
   const motion=r.actions===0?'No motion executed. ':'';
   const reply=state.events?.find(e=>e.type==='unverified_report');
   text('outcome',motion+label+' · '+pretty(r.stop)+(state.blocker?' · '+state.blocker:'')+
    (state.frames?' · Replay is free.':' · No recording available.')+(reply?' '+reply.detail:''))
 }else if(p==='stopped')text('outcome','Stopped. The recording may be incomplete.');
 activity(match)
}
function sync(){
 const s=state.scene;if(!s)return;
 const draft=$('task').value===s.task?$('prompt').value:'';
 $('env').value=s.env;environment();$('task').value=s.task;choose();
 $('seed').value=s.seed;$('idx').value=s.index;
 $('tracking').value=s.tracking?'experimental':'default';
 if(state.model)$('model').value=state.model;
 $('prompt').value=state.instruction??draft
}
async function refresh(force=false){
 const request=++version;
 try{
   const response=await fetch('/state'),data=await response.json();
   if(version!==request)return;
   const changed=data.scene?.id!==state.scene?.id||data.run!==state.run;
   state=data;online=true;
   if(force||changed)sync();render()
 }catch{if(version===request){online=false;render()}}
}
async function send(data){
 if(busy)return;
 busy=true;version++;render();text('error','');
 try{
   const r=await fetch(data.action==='stop'?'/stop':'/start',{method:'POST',
    headers:{'Content-Type':'application/json'},body:JSON.stringify(data)});
   const body=await r.json();if(!r.ok)throw Error(body.error);
   await refresh()
 }catch(e){text('error',e.message)}finally{busy=false;render()}
}
$('env').onchange=environment;$('suite').onchange=filter;$('search').oninput=filter;
$('task').onchange=choose;$('idx').oninput=$('seed').oninput=$('prompt').oninput=render;
$('tracking').onchange=render;
$('preview').onclick=()=>send({action:'preview',task:$('task').value,tracking:$('tracking').value==='experimental',
 seed:$('seed').value?Number($('seed').value):null,index:$('idx').value?Number($('idx').value):null});
$('random').onclick=()=>{$('seed').value=$('idx').value='';$('preview').click()};
$('run').onclick=()=>send({action:'run',scene:state.scene.id,model:$('model').value,
 previous:state.run,instruction:$('prompt').value});
$('stop').onclick=()=>send({action:'stop'});
async function poll(){
 try{
   if(!Object.keys(tasks).length){tasks=await (await fetch('/tasks')).json();environment()}
   if(!busy)await refresh()
 }catch{online=false;render()}
 setTimeout(poll,900)
}
poll()
</script></body></html>"""
