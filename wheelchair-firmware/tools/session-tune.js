// Profile-specific reach only. Tuning and drive constants shared by riders are excluded.
const wire=new ConfigWire.Link(), cmd=ConfigWire.commands;
const directions=['Forward','Reverse','Left','Right'];
let sourceStable=false,ioAt=0,pending=0,stable=false;
let mode='',modeAt=0,slot=0,epoch=0,busy=false,values=null,undo=null,proposal=null;
let sensorAt=0,calibrated=false,failed=false,saveEvent='',lastTick=-1,corner=false;
let trace=[];
let peaks=[0,0,0,0], samples=0, capturing=false;
function invalidate(){
 if(capturing)logEntry('Interrupted attempt','Connection or profile changed');
 attempt=settings=batt=speedSlot=null;hidePoint();
 ioAt=0;stable=false;pending=0;epoch++; slot=0; mode=''; modeAt=0; values=undo=proposal=null;
 sensorAt=0; calibrated=corner=false; lastTick=-1; saveEvent='';
 el('slot').textContent='—';el('values').textContent='';el('plan').textContent='';
 capturing=false;trace=[];samples=0;el('summary').textContent='';stopSample();refresh();
}
function observe(line){
 const parts=line.trim().split(',');
 if(parts.length===19 && /^\d+$/.test(parts[0]) && /^(LEAN|REMOTE|ASSIST|DISARM)$/.test(parts[18])){
  const tick=Number(parts[0]);
  if(tick<lastTick)invalidate();
  if(capturing&&parts[18]==='LEAN')trace.push(parts.slice(0,18).map(Number));
  lastTick=tick;mode=parts[18];modeAt=Date.now();
 }
 const io=line.match(/^DBG IO .* prof=(\d+)\/\d+\/(.) btn=\d+ pend=(\d+) act=(\d+) sel=(\w+) cur=(\w+)/);
 if(io){
  if(slot!==Number(io[4]))invalidate();
  slot=Number(io[4]);pending=Number(io[3]);ioAt=Date.now();
  sourceStable=io[1]==='1' && io[2]==='S' && !pending && io[5]==='DISARM' && io[6]==='DISARM';
  stable=io[1]==='2' && io[2]==='S' && !pending && io[5]==='DISARM' && io[6]==='DISARM';
  el('slot').textContent=slot||'None';
 }
 const profile=line.match(/^DBG EVT \d+ profile slot=(\d+)$/);
 if(profile){invalidate();slot=Number(profile[1]);el('slot').textContent=slot}
 if(/Profile \d+ unavailable/.test(line))invalidate();
 if(/^DBG EVT \d+ settings-saved /.test(line))saveEvent=line;
 if(/Calibration rejected|would-disarm|DBG VFAULT .*code=[1-9]/.test(line)){failed=true;proposal=null}
 if(line.startsWith('DBG SENSORS ')){
  sensorAt=Date.now();calibrated=line.includes(' calibrated=1 ');corner=/layout=corner/i.test(line);
  if(line.includes(' railed=1'))failed=true;
 }
 if(capturing && line.startsWith('DBG COP ')){
  const [, , , , ,dx,dy]=line.split(/ +/).map(Number);
  if(Number.isFinite(dx)&&Number.isFinite(dy)){
   [dy,-dy,-dx,dx].forEach((v,i)=>peaks[i]=Math.max(peaks[i],v));samples++;
  }
 }
}
function stopSample(){
 capturing=false;el('sample').textContent='Start one attempt';
 el('peaks').textContent=samples? samples+' readings · peak travel from neutral in inches · '+directions.map((d,i)=>d+' '+peaks[i].toFixed(2)).join(' / '):'No measured travel yet';
}
el('sample').onclick=()=>{
 if(capturing){
  stopSample();
  const peak=(...indices)=>trace.reduce((best,row)=>indices.reduce((v,i)=>Number.isFinite(row[i])?Math.max(v,Math.abs(row[i])):v,best),-1);
  const stages=[peak(7,8),peak(9,10),peak(11,12),peak(14,15)];
  const [ask,target,sent,wheel]=stages;
  const summary=!trace.length?'No LEAN drive samples. Check mode and calibration.':
   stages.includes(-1)?'Some drive feedback was missing. Check the link before diagnosing.':
   !ask?'No drive request registered. Check the calibrated indicator and seat travel.':
   !target?'The chair saw a request but produced no wheel target. Check the log before changing reach.':
   !sent?'Wheel targets appeared without a smoothed command. Review the drive log.':
   !wheel?'Wheel commands appeared without measured movement. Check wheel feedback and hardware.':
   'The drive requested movement and wheel motion was reported.';
  const detail=trace.length?' Peak absolute values · request '+(ask<0?'?':ask.toFixed(2))+' · target / smoothed / actual RPM '+stages.slice(1).map(v=>v<0?'?':v.toFixed(1)).join(' / '):'';
  const current=el('direction').value+' · '+summary+detail;
  el('summary').textContent=current;finishReview(stages);refresh();return;
 }
 if(busy||recording)return;
 beginReview();trace=[];
 samples=0;peaks.fill(0);capturing=true;el('sample').textContent='Finish attempt';el('peaks').textContent='Collecting seat movement…';
};
function block(){
 if(!wire.port || Date.now()-modeAt>1200)return 'Waiting for current drive mode';
 if(mode!=='DISARM')return 'Switch to DISARM to make changes';
 if(Date.now()-ioAt>2400)return 'Waiting for live profile confirmation';
 if(pending)return 'Profile '+pending+' pending · active profile '+slot;
 if(!stable)return 'Check profile knob 2 and DISARM';
 if(slot!==2)return 'Waiting for a confirmed switch to profile 2';
 if(failed)return 'Check the recorded fault or calibration rejection before tuning. Resolve it and reconnect.';
 if(Date.now()-sensorAt>3500 || !corner)return 'Waiting for fresh corner sensor data';
 return '';
}
function refresh(){
 checkpointButtons();
 el('who').disabled=capturing;el('sample').disabled=busy||!!recording;
 el('collect').disabled=capturing||busy;
 el('mode').textContent=(Date.now()-modeAt<1200?mode:'Unknown')+' · '+(block()||'Profile 2 confirmed');
 el('inspect').disabled=busy||capturing||!wire.port;
 el('copy').disabled=busy||!sourceStable||slot!==1||Date.now()-ioAt>2400||mode!=='DISARM';
 el('direction').disabled=el('feel').disabled=busy||capturing;
 el('read').disabled=busy||capturing||!wire.port;
 el('apply').disabled=busy||capturing||!!block()||!proposal;
 el('undo').disabled=busy||capturing||!!block()||!undo||!values||values[undo.i]!==undo.from;
}
setInterval(refresh,250);
const field=i=>({id:92+i,type:ConfigWire.types.f32});
async function readOne(i){
 const reply=await wire.request(cmd.read,ConfigWire.idBody(92+i));
 const n=ConfigWire.readValue(field(i),reply);reply.done();
 if(!Number.isFinite(n)||n<Math.fround(1.2)||n>6)throw Error('Unexpected reach. Check firmware.');
 return n;
}
async function snapshot(){
 const a=[];
 for(let i=0;i<4;i++)a.push(await readOne(i));
 return a;
}
function show(a){
 values=a;
 el('values').textContent=directions.map((d,i)=>d+' '+a[i].toFixed(2)+'″').join('  ·  ');
}
function suggest(){
 proposal=null;
 const i=el('direction').selectedIndex,feel=el('feel').value;
 let text={
 none:'Check calibration and all four raw sensors first. Reach cannot fix a rejected calibration or a missing signal.',
 wrong:'Compare forward and reverse travel during a single backward lean. If forward travel dominates, check seat loading and backrest contact before changing reach.',
 stop:'Stopping lurch can involve braking compensation or body movement. Reach changes the whole direction. Keep it unchanged and save this attempt for review.',
 pivot:'Turn exit and overshoot involve wheel braking and turn control. Save the attempt for firmware review. Do not compensate by changing reach.',
 }[feel];
 if(!text && !values)text='Read the four reaches first.';
 if(!text){
  const from=values[i],sign=feel==='hard'?-1:1;
  const to=Math.fround(Math.round((from+sign*.1)*100)/100);
  if(to<Math.fround(1.2)||to>6)text='At the allowed limit. No further step in this direction.';
  else{
   proposal={i,from,to};
   text=directions[i]+' · '+from.toFixed(2)+' → '+to.toFixed(2)+' inches. '+(sign<0?'Less lean will request the same response.':'More lean will be needed for the same response.')+' Repeat the same movement and ask Parker if it felt easier to control.';
  }
 }
 el('plan').textContent=text;refresh();
}
el('direction').onchange=el('feel').onchange=suggest;
el('undo').onclick=()=>{
 if(!undo)return;
 proposal=undo;el('plan').textContent='Restore '+directions[undo.i]+' to '+undo.to.toFixed(2)+' inches. Confirm below.';refresh();
};
function guard(e){
 if(e!==epoch||block())throw Error(block()||'Profile changed. Read again.');
}
async function run(write){
 if(busy||capturing)return;
 const e=epoch,p=proposal, msg=el('result');
 busy=true;refresh();
 try{
  msg.textContent='Reading current values…';
  const a=await snapshot();
  if(e!==epoch)throw Error('Profile changed. Read again.');
  if(!write){show(a);suggest();msg.textContent='Read from chair. Check the profile above.';return}
  guard(e);
  if(!p||proposal!==p||!values||a.some((v,j)=>v!==values[j]))throw Error('Settings changed. Read again.');
  const {i,from,to}=p;
  logEntry('Requested edit',directions[i]+' '+from.toFixed(2)+' → '+to.toFixed(2)+' inches');
  undo={i,from:to,to:from};
  saveEvent='';proposal=null;
  msg.textContent='Applying one change. Stay in DISARM until verified.';
  const reply=await wire.request(cmd.set,ConfigWire.setBody(field(i),to));
  const ack=ConfigWire.readValue(field(i),reply);reply.done();
  if(ack!==to)throw Error('Unexpected acknowledgement.');
  const end=Date.now()+6500;
  while(!saveEvent && Date.now()<end){await new Promise(r=>setTimeout(r,100));guard(e)}
  const after=await snapshot();guard(e);
  if(after.some((v,j)=>v!==(j===i?to:a[j])))throw Error('Read-back mismatch.');
  show(after);settings=null;
  if(!/why=settings-changed profile=2 profileOk=1 mainOk=1 /.test(saveEvent))throw Error('Profile save not confirmed.');
  logEntry(p.restore?'Restored':'Verified edit',directions[i]+' '+from.toFixed(2)+' → '+to.toFixed(2)+' inches · '+reaches(after));
  msg.textContent=directions[i]+' verified and saved to profile 2. Repeat the attempt or restore the previous value.';
  el('plan').textContent=p.restore?(checkpoint.a.every((n,j)=>after[j]===n)?'All reaches restored.':'Choose Review restore for the next direction.'):'';
 }catch(err){
  if(write)logEntry('Unverified edit',err.message);
  values=proposal=null;el('values').textContent='';el('plan').textContent='';
  msg.textContent=err.message+(write?' Change unverified. It may have applied. Read again before proceeding.':'');
 }finally{busy=false;refresh()}
}
el('read').onclick=()=>run(false);
el('apply').onclick=()=>run(true);
suggest();

let backup=null;
async function names(){
 const r=await wire.request(cmd.profileList);
 if(r.u8()!==7)throw Error('Unknown profile format.');
 const list=Array.from({length:7},()=>{
  if(!r.u8())return null;
  const name=new TextDecoder().decode(r.bytes.slice(r.offset,r.offset+24)).split('\0')[0];
  r.offset+=24;return name||'Unnamed';
 });
 r.done();return list;
}
async function stored(index){
 let bytes=[],total;
 do{
  const n=bytes.length;
  const r=await wire.request(cmd.profileRead,Uint8Array.of(index,n&255,n>>8));
  const size=r.u16(),chunk=r.bytes.slice(r.offset);
  if(!size||size>415||(n&&size!==total)||!chunk.length||n+chunk.length>size)throw Error('Incomplete profile.');
  total=size;bytes.push(...chunk);
 }while(bytes.length<total);
 return bytes;
}
async function setup(copy){
 if(busy)return;
 busy=true;refresh();
 const msg=el('profiles'),e=epoch;
 el('copy').hidden=true;
 try{
  msg.textContent='Checking saved profiles…';
  const list=await names();
  if(list[0]===null)throw Error('Slot 1 has no stored profile.');
  const bytes=await stored(0);
  if(!copy){
   const response=await fetch('/marker',{method:'POST',headers:{'X-Lean':'TOKEN'},body:JSON.stringify({profile:1,name:list[0],bytes})});
   if(!response.ok)throw Error('Could not save the backup.');
   backup=bytes;
   msg.textContent='Saved a local backup of 1 · '+list[0]+'. '+(list[1]===null?'Slot 2 is empty.':'Slot 2 contains '+list[1]+'. Verify who owns it before tuning.');
   el('copy').hidden=list[1]!==null;return;
  }
  if(list[1]!==null||!backup||String(backup)!==String(bytes))throw Error('Profiles changed. Inspect again.');
  const check=()=>{
   if(e!==epoch||slot!==1||pending||mode!=='DISARM'||Date.now()-modeAt>1200||Date.now()-ioAt>2400||!sourceStable)
    throw Error('Keep profile 1 selected in DISARM and check the link.');
  };
  check();
  const begin=new Uint8Array(27);
  begin.set([1,bytes.length&255,bytes.length>>8]);begin.set(new TextEncoder().encode('Parker'),3);
  (await wire.request(cmd.profileBegin,begin)).done();
  for(let i=0;i<bytes.length;i+=40){
   check();(await wire.request(cmd.profileChunk,Uint8Array.of(i&255,i>>8,...bytes.slice(i,i+40)))).done();
  }
  check();(await wire.request(cmd.profileCommit)).done();
  if(String(await stored(1))!==String(bytes)||(await names())[1]!=='Parker')throw Error('Copy not verified.');
  msg.textContent='Parker’s copy verified. Now select profile 2 with the knob.';
 }catch(err){msg.textContent=err.message+(copy?' Inspect saved profiles before retrying.':'')}
 finally{busy=false;refresh()}
}
el('inspect').onclick=()=>setup(false);
el('copy').onclick=()=>setup(true);
