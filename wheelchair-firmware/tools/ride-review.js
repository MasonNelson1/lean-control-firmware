// Each attempt is scoped to the rider selected before recording and to one build.
const attempts=[],journal=[];
let speedSlot=null,checkpoint=null,attempt=null,settings=null,batt=null,lastPoint=0;
const buildId=()=>el('stamp').textContent;
const reaches=a=>a.map(x=>x.toFixed(2)).join(' / ');
function logEntry(kind,message){
 const line=new Date().toISOString()+' · '+buildId()+' · slot '+slot+' · '+kind+' · '+message;
 journal.push(line);
 el('logbook').textContent=journal.slice(-8).reverse().join('\n');
 fetch('/marker',{method:'POST',headers:{'X-Lean':'TOKEN'},body:JSON.stringify({report:line})})
 .then(r=>{if(!r.ok)throw Error()}).catch(()=>{el('disk').textContent='Automatic save failed. Download a copy now.'});
}
function clearReview(){
 attempts.length=journal.length=0;checkpoint=attempt=settings=batt=null;
 for(const id of ['logbook','score','analysis','checkpoint','feedback','disk','rating'])el(id).textContent='';
}
function hidePoint(){
 lastPoint=0;el('dot').setAttribute?.('visibility','hidden');
 el('location').textContent='Waiting for seat pressure';
}
function reviewLine(line){
 if(line.startsWith('DBG IO ')){
  const dial=line.match(/ spd=(\d+)\/\d+\/S /);
  speedSlot=dial?Number(dial[1]):null;
  if(attempt&&speedSlot!==attempt.speed)attempt.changed=true;
 }
 if(line.startsWith('DBG COP ')){
  const [x,y]=line.split(/ +/).slice(3,5).map(Number);
  if(!Number.isFinite(x)||!Number.isFinite(y)){hidePoint();return}
  lastPoint=Date.now();
  el('dot').setAttribute?.('cx',String(150+x*18));
  el('dot').setAttribute?.('cy',String(103-y*18));
  el('dot').setAttribute?.('visibility','visible');
  el('location').textContent='Plate position · X '+x.toFixed(2)+'″  Y '+y.toFixed(2)+'″';
 }
 if(line.startsWith('DBG R ')){
  const raw=line.split(' ').slice(3).map(Number);
  if(raw.length===4&&raw.every(Number.isFinite))raw.forEach((n,i)=>el('corner'+i).textContent=n);
 }
 if(/^DBG EVT .*settings rev=/.test(line)){
  settings=null;if(attempt)attempt.changed=true;
 }
 if(line.startsWith('DBG SET ')){
  const fields=Object.fromEntries(line.split(' ').slice(3).map(x=>x.split('=')));
  const a=['rf','rb','rl','rr','b','l','t'].map(k=>Number(fields[k]));
  if(a.every(Number.isFinite)){
   settings={time:Date.now(),a};
   if(capturing&&attempt?.settings&&String(attempt.settings)!==String(a))attempt.changed=true;
  }
 }
 const limit=line.match(/^DBG BATT \d+ lim=([\d.]+)/);
 if(limit){
  batt={time:Date.now(),limit:Number(limit[1])};
  if(capturing&&attempt&&batt.limit!==7.5)attempt.changed=true;
 }
 if(/would-disarm|Calibration rejected|reach .*refused|^DBG VFAULT|^DBG EVT .*fallback/i.test(line))logEntry('Event',line);
}
setInterval(()=>{
 const now=Date.now();
 const missing=[];
 if(!settings||now-settings.time>15000)missing.push('reaches and compensation');
 if(!batt||now-batt.time>3500)missing.push('regen');
 else if(batt.limit!==7.5)missing.push('review regen '+batt.limit+' A against fallback events');
 if(!speedSlot||!slot||now-ioAt>2400)missing.push('profile and speed dial');
 if(!buildId()||buildId()==='—')missing.push('build');
 el('comparisonReady').textContent=missing.length?'Comparison unavailable · '+missing.join(', '):'Comparison data present · profile '+slot+' · speed dial '+speedSlot+' · '+reaches(settings.a.slice(0,4))+' inches';
 if(lastPoint&&Date.now()-lastPoint>1500)hidePoint();
 if(Date.now()-sensorAt>3500)for(let i=0;i<4;i++)el('corner'+i).textContent='—';
},500);
function beginReview(){
 const now=Date.now();
 attempt={id:attempts.length+1,rider:el('who').value,dir:directions[el('direction').selectedIndex],
  build:buildId(),slot,speed:now-ioAt<2400?speedSlot:null,settings:settings&&now-settings.time<15000?settings.a.slice():null,
  limit:batt&&now-batt.time<3500?batt.limit:null};
 el('rating').textContent='Recording attempt '+attempt.id;
 el('analysis').textContent=el('score').textContent='';
}
function motion(rows){
 const result={start:null,stop:null};
 if(rows.length<5)return {...result,note:'No complete LEAN trace yet. Include a still start, movement and a full stop.'};
 const wheel=r=>Math.max(Math.abs(r[14]),Math.abs(r[15]));
 const demand=r=>Math.max(Math.abs(r[7]),Math.abs(r[8]));
 if(rows.some((r,i)=>![0,7,8,9,10,11,12,14,15].every(j=>Number.isFinite(r[j]))||
    (i&&(r[0]<=rows[i-1][0]||r[0]-rows[i-1][0]>300))))
  return {...result,note:'Missing feedback or a gap over 300 ms. Repeat before comparing response times.'};
 const request=rows.findIndex(r=>demand(r)>=.1);
 if(request<0)return {...result,note:'No request reached 10%. Check neutral calibration and seat movement first.'};
 const moving=rows.findIndex((r,i)=>i>=request&&wheel(r)>=5);
 if(moving<0)return {...result,note:'Request detected but wheels stayed below 5 RPM. Review target, smoothed command and wheel feedback before changing reach.'};
 if(request>0&&rows.slice(0,request).every(r=>wheel(r)<5))result.start=rows[moving][0]-rows[request][0];
 const release=rows.findIndex((r,i)=>i>moving&&demand(r)<.05);
 let note='Start timing measures request to wheel motion. ';
 if(release>=0){
  const stop=rows.findIndex((r,i)=>i>=release&&wheel(r)<5&&rows[i+1]&&wheel(rows[i+1])<5);
  const rebound=rows.slice(release+1,stop<0?undefined:stop+1).some(r=>demand(r)>=.1);
  if(rebound)note+='Request rose again before stopping. Compare body movement with the input trace before changing braking.';
  else if(stop>=0){
   result.stop=rows[stop][0]-rows[release][0];
   const smooth=rows.findIndex((r,i)=>i>=release&&Math.max(Math.abs(r[11]),Math.abs(r[12]))<5);
   note+=smooth>=release&&smooth<stop?'The smoothed command eased before the wheels slowed. Review wheel feedback and braking.':'Compare the command taper with the rider’s report of the stop.';
  }else note+='No sustained stop captured. Leave recording on until both wheels settle.';
 }else note+='No release captured. Include the return to neutral.';
 if(result.start!==null){
  const target=rows.findIndex((r,i)=>i>=request&&Math.max(Math.abs(r[9]),Math.abs(r[10]))>=5);
  const sent=rows.findIndex((r,i)=>i>=request&&Math.max(Math.abs(r[11]),Math.abs(r[12]))>=5);
  const delay=i=>i>=request&&i<=moving?(rows[i][0]-rows[request][0])+' ms':'unknown';
  note+=' From request · target '+delay(target)+' · smoothed '+delay(sent)+' · wheel '+result.start+' ms.';
 }
 return {...result,note};
}
function finishReview(stages){
 if(!attempt)return;
 const a=attempt;attempt=null;
 if(!a.speed||a.speed!==speedSlot||Date.now()-ioAt>2400||!settings||Date.now()-settings.time>15000||!batt||Date.now()-batt.time>3500)a.changed=true;
 Object.assign(a,motion(trace),{stages,travel:samples?peaks.slice():null,rows:trace.length});
 const prev=attempts.slice().reverse().find(x=>x.rider===a.rider&&x.dir===a.dir&&x.slot===a.slot&&x.speed===a.speed&&x.build===a.build&&x.rows&&!x.changed&&x.settings&&x.limit===7.5);
 attempts.push(a);
 if(a.changed)a.note+=' Settings, regen or telemetry continuity changed. Excluded from comparison.';
 const eligible=x=>x&&x.settings&&!x.changed&&x.limit===7.5&&x.rows&&x.slot&&x.build&&x.build!=='—'&&x.rider!=='Other';
 const pair=eligible(a)&&eligible(prev);
 const show=n=>n==null?'—':n+' ms';
 const line=x=>'#'+x.id+'  Start '+show(x.start)+'  ·  Stop '+show(x.stop)+'  ·  Control '+(x.score||'—')+'/5';
 a.compare=pair?prev.id:null;
 if(pair){
  const changes=a.settings.flatMap((n,i)=>n===prev.settings[i]?[]:[['Forward','Reverse','Left','Right','Braking','Launch','Turn'][i]+' '+prev.settings[i]+' → '+n]);
  a.note+=' '+(changes.length?'Changed since #'+prev.id+' · '+changes.join(', '):'Same reported reaches and compensations.');
 }
 a.description=line(a)+(pair?'\n'+line(prev):'\nNo matching comparison with confirmed settings and regen.');
 el('analysis').textContent=a.note;
 el('score').textContent=a.description;
 el('rating').textContent='Rate #'+a.id+' · '+a.rider+' · '+a.dir;
 logEntry('Attempt #'+a.id,a.rider+' · '+a.dir+' · speed dial '+(a.speed||'unknown')+' · '+a.description+' · '+a.note+
  ' · reach F/B/L/R and compensation brake/launch/turn '+(a.settings?.join('/')||'unknown')+
  ' · regen '+(a.limit??'unknown')+' · peak request/target/smoothed/wheel '+stages.join('/')+
  ' · peak lean F/B/L/R '+(a.travel?.join('/')||'unknown'));
}
function rate(value){
 const a=attempts.at(-1);
 if(!a||capturing||!a.rows){el('rating').textContent='Finish an attempt first.';return}
 a.score=value;
 const old=attempts.find(x=>x.id===a.compare);
 const verdict=old?.score?['Worse','Same','Better'][Math.sign(value-old.score)+1]+' vs #'+old.id:'First rating for this comparison';
 el('score').textContent=a.description.replace(/Control [^/]+\/5/,'Control '+value+'/5');
 el('rating').textContent='#'+a.id+' · '+value+'/5 · '+verdict;
 logEntry('Rider rating','#'+a.id+' · '+value+'/5 · '+verdict);
}
for(let i=1;i<=5;i++)el('rate'+i).onclick=()=>rate(i);
for(const [id,label] of Object.entries({effort:'Too much effort',sensitive:'Too sensitive',jolt:'I felt a jolt',good:'Feels right',pause:'I need a break'})){
 el(id).onclick=()=>{
  const a=attempt||attempts.at(-1);
  el('feedback').textContent=label+(id==='pause'?' · Tell the operator now. This button does not stop the chair.':'');
  logEntry('Feedback',(a?'#'+a.id+' '+a.rider:el('who').value)+' · '+label);
 };
}
el('download').onclick=()=>{
 const content=['LEAN session · '+buildId(),'Source log · SESSIONFILE','Reach values in inches, forward / reverse / left / right',
  ...journal,'','Seat checks',...checks.filter(Boolean).map(c=>c.pose+' · '+c.raw.join('/')+' · '+c.finding)].join('\n');
 const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([content],{type:'text/plain'}));
 a.download='LEAN-'+buildId()+'-'+Date.now()+'.txt';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1000);
};

// Restore through the same one-field confirmation, acknowledgement and save checks as an edit.
function checkpointButtons(){
 const disabled=busy||capturing||!!block()||!buildId()||buildId()==='—';
 el('pin').disabled=disabled||!!recording;
 el('restore').disabled=disabled||!!recording||!checkpoint||checkpoint.build!==buildId()||checkpoint.slot!==slot;
}
async function checkpointAction(save){
 if(busy||capturing||block()||!buildId()||buildId()==='—')return;
 const e=epoch,build=buildId();
 if(!save&&(checkpoint?.build!==build||checkpoint.slot!==slot))return;
 busy=true;proposal=null;refresh();el('plan').textContent='';
 try{
  const a=await snapshot();guard(e);
  if(build!==buildId())throw Error('Build changed.');
  show(a);
  if(save){
   checkpoint={a,build,slot};
   el('checkpoint').textContent=riders[slot]+' · saved for this tab · '+build+' · '+reaches(a)+' inches';
   logEntry('Known-good reaches',reaches(a));
  }else{
   const i=a.findIndex((n,j)=>n!==checkpoint.a[j]);
   if(i<0){el('plan').textContent='All four reaches match the restore point.';return}
   proposal={i,from:a[i],to:checkpoint.a[i],restore:true};
   el('plan').textContent='Restore '+directions[i]+' · '+a[i].toFixed(2)+' → '+checkpoint.a[i].toFixed(2)+' inches. Confirm this change below.';
  }
 }catch(err){el('result').textContent=err.message+' No change sent.'}
 finally{busy=false;refresh()}
}
el('pin').onclick=()=>checkpointAction(true);
el('restore').onclick=()=>checkpointAction(false);
