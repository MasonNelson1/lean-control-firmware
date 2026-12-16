// No serial connection. All state belongs to this page.
let chair, tick=0, profile, occupied, pendingBytes=[], before;
const base=[1.8,1.6,2,2].map(Math.fround);
const mockFetch=async()=>({ok:true,text:async()=>new Date().toLocaleTimeString()});
wire.port={};
wire.request=async(c,b)=>{
 const reader=bytes=>new ConfigWire.Reader(Uint8Array.from(bytes));
 if(c===cmd.profileList){
  let bytes=[7];
  for(const name of ['Mason',occupied?'Parker':'']){
   bytes.push(name?1:0);
   if(name)bytes.push(...new TextEncoder().encode(name),...Array(24-name.length).fill(0));
  }
  return reader([...bytes,0,0,0,0,0]);
 }
 if(c===cmd.profileRead)return reader([4,0,1,2,3,4]);
 if(c===cmd.profileBegin){pendingBytes=[];return reader([])}
 if(c===cmd.profileChunk){pendingBytes.push(...b.slice(2));return reader([])}
 if(c===cmd.profileCommit){
  occupied=true;el('switch').hidden=false;return reader([]);
 }
 const v=new DataView(b.buffer),i=v.getUint16(0,true)-92;
 if(c===cmd.set){
  chair[i]=v.getFloat32(2,true);
  observe('DBG EVT 123 settings-saved why=settings-changed profile=2 profileOk=1 mainOk=1 bytes=408');
 }
 return {get(){return chair[i]},done(){}};
};
function pulse(){
 const pose=recording?.index??-1;
 const i=pose>=3?pose-3:el('direction').selectedIndex;
 const phase=trace.length;
 const travel=j=>Math.max(0,Math.min(1.3,(j-2)*.27,(18-j)*.27));
 const d=pose>=3?[1.5,0.85,1.1,1.45][i]:capturing?travel(phase):0;
 const dx=i===2?-d:i===3?d:0,dy=i===0?d:i===1?-d:0;
 const ask=Math.pow(Math.min(1,d/chair[i]),2),rpm=ask*65;
 const wheel=capturing?Math.pow(Math.min(1,travel(phase-2)/chair[i]),2)*52:0;
 const row=[(++tick)*150,440,530,550,434,0,0,i<2?ask:0,i>=2?ask:0,rpm,rpm,rpm*.9,rpm*.9,0,wheel,wheel,0,0,capturing?'LEAN':'DISARM'];
 const raw=pose===0?[391,406,427,400]:pose===1?[670,803,840,630]:[550+dy*50-dx*40,765-dy*50-dx*40,780-dy*50+dx*40,530+dy*50+dx*40].map(Math.round);
 const lines=['DBG R '+tick+' '+raw.join(' '),row.join(','),'DBG IO spd=1/123/S prof='+profile+'/100/S btn=0000 pend=0 act='+profile+' sel=DISARM cur=DISARM',
 'DBG SENSORS raw='+raw.join('/')+' calibrated=1 calActive=0 railed=0 layout=CORNER',
 'DBG COP 123 '+dx+' '+dy+' '+dx.toFixed(2)+' '+dy.toFixed(2)+' 999','DBG SET 1 why=periodic b=0.2 l=0.2 t=0.235 rf='+chair[0]+' rb='+chair[1]+' rl='+chair[2]+' rr='+chair[3],'DBG BATT 1 lim=7.5 rbL=7.5','DBG BOOT stamp=DEMO'].join('\n');
 report(lines);if(capturing&&phase===22)el('peaks').textContent='Simulated stop complete. Choose Finish attempt.';el('last').textContent=lines;refresh();
}
function startPractice(n){
 clearChecks();reset();clearReview();el('who').value='Parker';profile=n;occupied=n===2;chair=base.slice();failed=false;
 for(const id of ['summary','history','profiles','saved','result','note','events']){el(id).textContent=''}
 el('note').value='';el('switch').hidden=el('copy').hidden=true;
 el('feel').value='hard';el('direction').selectedIndex=0;
 pulse();pulse();run(false);
}
button.onclick=()=>startPractice(2);
el('setupDemo').onclick=()=>startPractice(1);
el('switch').onclick=()=>{profile=2;el('switch').hidden=true;pulse();pulse();run(false)};
startPractice(2);setInterval(pulse,150);
