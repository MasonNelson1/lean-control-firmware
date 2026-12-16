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
 startPractice(1);await new Promise(setImmediate);await setup(false);await setup(true);assert(occupied);
 console.log('Practice and seat check passed');
})`,ctx);
