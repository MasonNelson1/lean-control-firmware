// Observe only. Absolute plate coordinates work before a neutral calibration.
const poses=['Empty seat','Mason seated','Selected rider','Forward','Reverse','Left','Right'];
const corners=['Front left','Back left','Back right','Front right'];
let checks=[],recording=null;
function clearChecks(){
 el('exportCheck').disabled=true;recording=null;checks=[];el('pose').selectedIndex=0;
 el('comparison').textContent=el('advice').textContent='';
 el('collect').textContent='Measure for 3 seconds';el('pose').disabled=false;
}
function cancelCheck(message){
 recording=null;el('pose').disabled=false;el('collect').textContent='Measure for 3 seconds';
 el('advice').textContent=message;
}
function baselineLine(line){
 if(!recording)return;
 if(mode!=='DISARM'||epoch!==recording.epoch||Date.now()-modeAt>1200){
  cancelCheck('Interrupted. Confirm DISARM and repeat this measurement.');return;
 }
 const p=line.split(/ +/);
 if(p[0]!=='DBG')return;
 if(p[1]==='R'&&p.length===7&&p.slice(3).every(s=>/^\d+$/.test(s)))recording.raw.push(p.slice(3).map(Number));
 if(p[1]==='COP'&&p.length===8&&p.slice(3,5).every(s=>Number.isFinite(Number(s))))recording.xy.push(p.slice(3,5).map(Number));
}
function median(rows){
 return rows[0].map((_,i)=>{
  const a=rows.map(r=>r[i]).sort((x,y)=>x-y);
  return (a[Math.floor((a.length-1)/2)]+a[Math.floor(a.length/2)])/2;
 });
}
function comparePose(i,item,neutral){
 if(i===0)return 'Empty reference captured. These are sensor counts, not body weight.';
 const flags=item.raw.flatMap((n,j)=>n<382?[corners[j]+' below 382']:[]);
 if(flags.length)return flags.join(', ')+'. Inspect seat contact, preload and wiring. This sample is not a firmware calibration result.';
 if(!item.xy)return 'No usable pressure position. Check seat contact and sensor data.';
 if(i<3)return 'Seated reading captured. Compare the four corners with the empty seat.';
 if(!neutral?.xy)return 'Capture Selected rider at rest before comparing leans.';
 const x=item.xy[0]-neutral.xy[0],y=item.xy[1]-neutral.xy[1];
 const travel=[y,-y,-x,x],along=travel[i-3],cross=Math.abs(i<5?x:y);
 const detail=' · '+along.toFixed(2)+' in toward '+poses[i].toLowerCase()+' · '+cross.toFixed(2)+' in across';
 return (along<0?'Opposite direction recorded. Repeat before changing reach.':along===0?'No travel on the requested axis.':cross>along?'More movement across than along the requested axis.':'Movement registered in the requested direction.')+detail;
}
async function finishCheck(item){
 if(recording!==item)return;
 if(item.epoch!==epoch||!corner||Date.now()-sensorAt>3500||mode!=='DISARM'||Date.now()-modeAt>1200||item.raw.length<10)
  return cancelCheck('Not enough fresh DISARM data. Repeat this measurement.');
 const i=item.index;
 const result={pose:i===2?item.rider+' seated':poses[i],rider:item.rider,raw:median(item.raw),xy:item.xy.length>=10?median(item.xy):null,
               count:item.raw.length,profile:slot,time:new Date().toISOString(),build:el('stamp').textContent};
 if(i===0)checks=[];
 if(i===2)checks.length=3;
 checks[i]=result;el('exportCheck').disabled=false;
 result.finding=comparePose(i,result,checks[2]);
 el('comparison').textContent=['Median counts    FL    BL    BR    FR',...checks.filter(Boolean).map(r=>
  r.pose.padEnd(15)+r.raw.map(n=>String(Math.round(n)).padStart(6)).join('')+'  '+(poses.indexOf(r.pose)>2?r.finding:''))].join('\n');
 cancelCheck(result.finding);
 if(i<6&&(!i||result.xy)&&!result.finding.includes('below 382'))el('pose').selectedIndex=i+1;
 try{
  const response=await fetch('/marker',{method:'POST',headers:{'X-Lean':'TOKEN'},body:JSON.stringify({baseline:result})});
  if(!response.ok)throw Error();
 }catch{el('advice').textContent+=' Local save failed. Keep this tab open.'}
}
el('collect').onclick=()=>{
 if(recording)return cancelCheck('Measurement cancelled.');
 if(mode!=='DISARM'||Date.now()-modeAt>1200||!corner||Date.now()-sensorAt>3500)
  return cancelCheck('Waiting for live DISARM and corner sensor readings.');
 const index=el('pose').selectedIndex;
 if(index>2&&(!checks[2]?.xy||checks[2].rider!==el('who').value||checks[2].profile!==slot||checks[2].build!==el('stamp').textContent||checks[2].raw.some(n=>n<382)))return cancelCheck('Measure Selected rider at rest first.');
 const item=recording={rider:el('who').value,index,epoch,raw:[],xy:[]};
 el('pose').disabled=true;el('collect').textContent='Cancel measurement';
 el('advice').textContent='Measuring '+poses[index]+'…';
 setTimeout(()=>finishCheck(item),3000);
};

el('exportCheck').onclick=()=>{
 const lines=checks.filter(Boolean).map(r=>[
  r.time,r.build,r.profile,r.pose,...r.raw,...(r.xy||['','']),r.count,'"'+r.finding.replaceAll('"','""')+'"'
 ].join(','));
 const csv='time,build,profile,rider,pose,front_left,back_left,back_right,front_right,x_inches,y_inches,samples,finding\n'+lines.join('\n');
 const a=document.createElement('a');
 a.href=URL.createObjectURL(new Blob([csv],{type:'text/csv'}));
 a.download='LEAN-seat-'+el('stamp').textContent+'-'+Date.now()+'.csv';
 a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1000);
};
