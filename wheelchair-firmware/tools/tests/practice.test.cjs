const vm=require('node:vm'),assert=require('node:assert/strict'),fs=require('node:fs'),path=require('node:path');
const dom={};
const page=fs.readFileSync(path.join(__dirname,'../../LEAN Practice.html'),'utf8');
assert(!/navigator\.serial|\bfetch\(/.test(page));
const ctx={document:{getElementById(id){return dom[id]??={value:'',selectedIndex:0}}},
 setInterval(){},setTimeout(){},TextDecoder,TextEncoder,setImmediate,assert,console};
vm.runInNewContext(page.split('<script>')[1].split('</script>')[0]+`
setImmediate(async()=>{
 for(let i=0;i<7;i++){
  assert.equal(el('pose').selectedIndex,i);
  el('collect').onclick();assert(recording);
  for(let n=0;n<18;n++)pulse();
  await finishCheck(recording);
  assert.equal(checks[i].count,18);
  if(i>2)assert.match(checks[i].finding,/requested direction/);
 }
 assert.match(checks[4].finding,/0.85 in/);
 assert.match(comparePose(4,checks[3],checks[2]),/Opposite/);
 assert.match(comparePose(2,{raw:[442,712,728,380]}),/Front right/);
 el('collect').onclick();const item=recording;
 mode='LEAN';baselineLine('DBG R 1 1 2 3 4');assert.equal(recording,null);
 await finishCheck(item);assert.equal(checks[6].count,18);
 pulse();await run(true);assert.equal(chair[0],Math.fround(1.7));
 el('undo').onclick();await run(true);assert.equal(chair[0],base[0]);
 await checkpointAction(true);assert(checkpoint);
 el('feel').value='touchy';suggest();await run(true);assert.notEqual(chair[0],base[0]);
 await checkpointAction(false);assert(proposal.restore);assert.notEqual(chair[0],base[0]);
 await run(true);assert.equal(chair[0],base[0]);pulse();
 function attemptDemo(){
  el('sample').onclick();
  for(let i=0;i<25;i++)pulse();
  el('sample').onclick();pulse();
 }
 attemptDemo();rate(2);attemptDemo();rate(4);
 assert.equal(attempts[1].compare,1);assert.match(el('rating').textContent,/Better/);
 assert.equal(attempts[1].start,300);assert.equal(attempts[1].stop,150);
 assert.match(el('location').textContent,/Plate position/);
 el('jolt').onclick();assert.match(journal.at(-1),/jolt/);
 el('who').value='Mason';attemptDemo();assert.equal(attempts[2].compare,null);
 const broken=trace.map(r=>r.slice());broken[2][15]=NaN;
 assert.equal(motion(broken).start,null);
 await setup();assert.match(el('profiles').textContent,/3 Caleb/);
 startPractice(3);await new Promise(setImmediate);assert.equal(slot,3);assert.equal(block(),'');
 await run(true);assert.match(el('result').textContent,/saved to profile 3/);
 console.log('Practice and seat check passed');
})`,ctx);
