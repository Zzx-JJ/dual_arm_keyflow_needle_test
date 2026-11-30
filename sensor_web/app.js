"use strict";
const $=id=>document.getElementById(id);
const colors=['#49dcad','#6aa7ff','#ffc36b'];
let history=[], lastSequence=-1, lastMode=null, lastBaseline=null, priorArrival=null, fetching=false;
const fmt=value=>Number.isFinite(value)?(value>=0?'+':'')+value.toFixed(2):'—';
function message(text){$('message').textContent=text||'';$('message').classList.toggle('hidden',!text);}
async function api(path,body){
  const response=await fetch(path,body===undefined?{cache:'no-store'}:{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
  const value=await response.json();if(!response.ok)throw new Error(value.error||'请求失败');return value;
}
async function action(path,body={}){try{message('');await api(path,body);await update();}catch(error){message(error.message);}}
async function refreshPorts(){
  try{
    const rows=await api('/api/ports'),previous=$('port').value;$('port').replaceChildren();
    const empty=document.createElement('option');empty.value='';empty.textContent='请选择传感器串口';$('port').append(empty);
    rows.forEach(row=>{const option=document.createElement('option');option.value=row.device;option.textContent=`${row.device} · ${row.description}${row.protected_motor?'（押手电机，禁止选择）':''}`;option.title=row.hwid;option.disabled=row.protected_motor;$('port').append(option);});
    if(Array.from($('port').options).some(row=>row.value===previous&&!row.disabled))$('port').value=previous;
  }catch(error){message(error.message);}
}
function showSensor(state){
  const statuses={disconnected:'未连接',connecting:'连接中',streaming:'数据正常',stale:'数据过期',error:'采集异常'},good=state.status==='streaming';
  const source=state.mode==='demo'?'演示数据 · 模拟':state.mode==='real'?'真实传感器':'未连接传感器';
  $('source-badge').textContent=source+' · '+(statuses[state.status]||state.status);
  $('source-badge').className='badge '+(['error','stale'].includes(state.status)?'error':state.mode==='demo'?'demo':state.mode==='real'?'real':'');
  $('status-detail').textContent=state.error||(state.age_ms===null?'等待有效三轴力数据':`数据年龄 ${state.age_ms.toFixed(0)} ms · 帧 ${state.sequence}${state.mode==='demo'?' · 不是真实受力':''}`);
  const active=['connecting','streaming','stale'].includes(state.status);$('connect').disabled=active;$('demo').disabled=active;$('disconnect').disabled=state.status==='disconnected';
  const sensors=state.sensors.slice().sort((a,b)=>a.module_index-b.module_index);
  for(let i=0;i<2;i++){
    $('sensor-'+i).classList.toggle('stale',!good);
    if(sensors[i]){
      const sensor=sensors[i];$('module-'+i).textContent='传感器 '+(i+1)+' · 模组 '+sensor.module_index;
      ['fx','fy','fz'].forEach((axis,n)=>$(axis+'-'+i).textContent=fmt(sensor.absolute_N[n]));
      $('origin-'+i).textContent=state.baseline_ready?'软件基线：'+sensor.baseline_N.map(v=>v.toFixed(2)).join(' / ')+' N（当前显示原始合力）':'软件基线：未设置';
    }else{
      $('module-'+i).textContent='传感器 '+(i+1);$('origin-'+i).textContent='软件基线：未设置';['fx','fy','fz'].forEach(axis=>$(axis+'-'+i).textContent='—');
    }
  }
  if(state.mode!==lastMode||state.sequence<lastSequence||state.baseline_revision!==lastBaseline){history=[];lastSequence=-1;priorArrival=null;}
  lastMode=state.mode;lastBaseline=state.baseline_revision;
  if(good&&state.sequence!==lastSequence){
    const now=Date.now();if(priorArrival!==null&&now-priorArrival>300)history.push({t:now-1,gap:true});
    history.push({t:now,sensors});priorArrival=now;lastSequence=state.sequence;
    while(history.length>4000||(history.length&&now-history[0].t>125000))history.shift();
  }
}
function draw(index){
  const canvas=$('plot-'+index),ratio=window.devicePixelRatio||1,width=canvas.clientWidth,height=canvas.clientHeight;
  if(canvas.width!==Math.round(width*ratio)||canvas.height!==Math.round(height*ratio)){canvas.width=Math.round(width*ratio);canvas.height=Math.round(height*ratio);}
  const ctx=canvas.getContext('2d');ctx.setTransform(ratio,0,0,ratio,0,0);ctx.clearRect(0,0,width,height);
  const left=44,right=9,top=12,bottom=25,w=width-left-right,h=height-top-bottom,seconds=Number($('window').value),end=Date.now(),begin=end-seconds*1000;
  const rows=history.filter(row=>row.t>=begin);let min=-1,max=1;
  rows.forEach(row=>{if(!row.gap&&row.sensors[index])row.sensors[index].absolute_N.forEach(v=>{min=Math.min(min,v);max=Math.max(max,v);});});
  const margin=(max-min)*.12;min-=margin;max+=margin;ctx.font='11px system-ui';ctx.lineWidth=1;
  for(let j=0;j<5;j++){
    const y=top+h*j/4;ctx.strokeStyle='#253346';ctx.beginPath();ctx.moveTo(left,y);ctx.lineTo(width-right,y);ctx.stroke();ctx.fillStyle='#7d92a9';ctx.textAlign='right';ctx.fillText((max-(max-min)*j/4).toFixed(1),left-8,y+3);
  }
  ctx.fillStyle='#7d92a9';ctx.textAlign='left';ctx.fillText('-'+seconds+'s',left,height-5);ctx.textAlign='right';ctx.fillText('现在',width-right,height-5);
  colors.forEach((color,axis)=>{
    ctx.strokeStyle=color;ctx.lineWidth=1.6;ctx.beginPath();let open=false,previous=null;
    rows.forEach(row=>{if(row.gap||!row.sensors[index]){open=false;return;}if(previous!==null&&row.t-previous>300)open=false;
      const x=left+(row.t-begin)/(seconds*1000)*w,y=top+(max-row.sensors[index].absolute_N[axis])/(max-min)*h;
      if(open)ctx.lineTo(x,y);else ctx.moveTo(x,y);open=true;previous=row.t;
    });ctx.stroke();
  });
  if(!rows.some(row=>!row.gap)){ctx.fillStyle='#7d92a9';ctx.textAlign='center';ctx.fillText('等待有效三轴力数据',left+w/2,top+h/2);}
}
async function update(){
  if(fetching)return;fetching=true;
  try{const data=await api('/api/state');showSensor(data.sensor);if(data.sensor.error)message(data.sensor.error);}
  catch(error){$('source-badge').textContent='界面服务离线';$('source-badge').className='badge error';message('无法连接本地监测服务：'+error.message);for(let i=0;i<2;i++)$('sensor-'+i).classList.add('stale');}
  finally{fetching=false;draw(0);draw(1);}
}
$('refresh').onclick=refreshPorts;
$('connect').onclick=()=>{if(!$('port').value)return message('请先选择传感器串口');action('/api/connect',{port:$('port').value,decode:$('decode').value});};
$('disconnect').onclick=()=>action('/api/disconnect');$('demo').onclick=()=>action('/api/demo');
$('window').onchange=()=>{draw(0);draw(1);};window.addEventListener('resize',()=>{draw(0);draw(1);});
refreshPorts();update();setInterval(update,50);
