const assert=require('node:assert/strict'),vm=require('node:vm'),fs=require('node:fs');
const dom={};
const ctx={document:{getElementById(id){return dom[id]??={value:'hard',selectedIndex:0}}},setInterval(){},setTimeout,TextDecoder,TextEncoder,fetch:async()=>({ok:true}),assert,console};
const page=fs.readFileSync(0,'utf8').split('<script>')[1].split('</script>')[0];
vm.runInNewContext(page+`
(async()=>{
 let chair=[1.8,1.6,2,2].map(Math.fround),writes=0;
 wire.port={};
 wire.request=async(c,body)=>{
  const v=new DataView(body.buffer),i=v.getUint16(0,true)-92;
  assert(i>=0&&i<4);
  if(c===cmd.set){
   writes++;chair[i]=v.getFloat32(2,true);
   observe('DBG EVT 123 settings-saved why=settings-changed profile=2 profileOk=1 mainOk=1 bytes=408');
  }else assert.equal(c,cmd.read);
  return {get(){return chair[i]},done(){}};
 };
 const io='DBG IO spd=1/123/S prof=2/100/S btn=0000 pend=0 act=2 sel=DISARM cur=DISARM';
 const live=()=>report('1,'+'0,'.repeat(17)+'DISARM\\nDBG SENSORS raw=410/610/611/415 calibrated=1 calActive=0 railed=0 layout=CORNER');
 observe(io.replace('act=2','act=1'));live();assert(block());
 observe(io);live();assert.equal(block(),'');
 observe(io.replace('pend=0','pend=2'));assert(block());observe(io);
 await run(false);assert.equal(proposal.to,Math.fround(1.7));
 mode='LEAN';await run(true);assert.equal(writes,0);
 live();await run(false);await run(true);assert.equal(writes,1);assert.equal(chair[0],Math.fround(1.7));
 el('undo').onclick();await run(true);assert.equal(chair[0],Math.fround(1.8));
 el('feel').value='none';suggest();assert.equal(proposal,null);
 el('feel').value='touchy';suggest();assert.equal(proposal.to,Math.fround(1.9));
 ioAt=0;assert(block());observe(io);
 el('sample').onclick();observe('DBG COP 123 0 0 -0.75 1.25 999');stopSample();
 assert.equal(peaks[0],1.25);assert.equal(peaks[2],0.75);
 observe('Calibration rejected: channel R');assert(block());
 observe(io.replace('prof=2','prof=1').replace('act=2','act=1'));live();
 const original=Array.from({length:408},(_,i)=>i%256);
 let saved=null,uploads=0,tmp=[];
 wire.request=async(c,b)=>{
  if(c===cmd.profileList){
   const r=[7,1, ...new TextEncoder().encode('Mason'),...Array(19).fill(0)];
   if(saved)r.push(1,...new TextEncoder().encode('Parker'),...Array(18).fill(0));else r.push(0);
   return new ConfigWire.Reader(Uint8Array.from([...r,0,0,0,0,0]));
  }
  if(c===cmd.profileRead){
   const data=b[0]===0?original:saved,n=b[1]+256*b[2];
   return new ConfigWire.Reader(Uint8Array.from([152,1,...data.slice(n,n+384)]));
  }
  if(c===cmd.profileBegin){uploads++;assert.equal(b[0],1)}
  else if(c===cmd.profileChunk)tmp.push(...b.slice(2));
  else if(c===cmd.profileCommit)saved=tmp;
  else assert.fail();
  return {done(){}};
 };
 await setup(false);assert.equal(el('copy').hidden,false);
 await setup(true);assert.equal(String(saved),String(original));
 assert.match(el('profiles').textContent,/copy verified/);
 await setup(true);assert.equal(uploads,1);
 console.log('Session simulation passed');
})()`,ctx);
