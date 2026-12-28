// Only served by the isolated Stonefish bridge.
document.title='潜巡 · 手动建图'
$('auto').disabled=false
$('auto').title='切换到自动导航（Nav2 盲设目标）'
$('title').textContent='前视相机 · 等待视频'
$('source').textContent='仿真初始化'
$('stop').lastChild.textContent='退出驾驶'
$('camera').querySelector('img').alt='正在等待实时左目'
document.querySelector('aside small').textContent='当前深度'
$('mapTitle').firstChild.textContent='实时地图'
$('telemetry').title='仿真反馈 · 上浮为正'
const pressed=new Set()
let mode='standby',ready=false,gamepad=false,lastState=0,lastMap=0,lastSend=0
const zero=[0,0,0,0]
function send(axes){
  return fetch('/drive',{method:'POST',headers:{'Content-Type':'application/json'},
    body:JSON.stringify(axes),keepalive:true,signal:AbortSignal.timeout(300)})
    .then(r=>{if(!r.ok)throw Error()}).catch(()=>{ready=false;pressed.clear()})
}
function halt(){
  pressed.clear()
  send(zero)
  mode='standby'
  for(const id of Object.keys(modes))$(id).setAttribute('aria-pressed',String(id===mode))
  panel.hidden=true
}
function input(pad){
  pressed.clear()
  send(zero)
  gamepad=pad
  inputChoice(!pad)
  $('detail').textContent=pad?'按手柄任意键连接。按住 LB 驾驶，左杆移动，右杆升降和转向。':'W/S 前后　A/D 横移　↑/↓ 升降　←/→ 转向　空格悬停'
}
$('keys').onclick=()=>input(false)
$('pad').onclick=()=>input(true)
function choose(id){
  if(id==='expand')return
  if(id==='auto'){
    halt()
    mode='auto'
    for(const k of Object.keys(modes))$(k).setAttribute('aria-pressed',String(k===mode))
    const gx=Number($('x').value),gy=Number($('y').value)
    const picked=($('x').value!==''&&$('y').value!==''&&Number.isFinite(gx)&&Number.isFinite(gy))?{goal:[gx,gy]}:{}
    fetch('/auto',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(picked)}).catch(()=>{})
    $('modeTitle').textContent=picked.goal?('自动巡检 · 目标 ('+gx.toFixed(2)+', '+gy.toFixed(2)+')'):'自动巡检 · Nav2 盲设目标'
    $('inputs').hidden=true
    panel.hidden=true
    return
  }
  halt()
  if(id==='stop'||id==='standby')return
  mode=id
  $('standby').setAttribute('aria-pressed','false')
  $(id).setAttribute('aria-pressed','true')
  if(id==='manual'){
    swap(false)
    $('modeTitle').textContent='手动驾驶 · 松键保持当前位置'
    $('inputs').hidden=false
    input(gamepad)
    panel.hidden=false
  }
}
$('actions').onclick=$('controls').onclick=e=>{
  const button=e.target.closest('button')
  if(button)choose(button.id)
}
window.onkeydown=e=>{
  if(e.target.tagName==='INPUT')return
  if(e.code==='Escape'){halt();swap(false);return}
  if(e.code==='Space'){e.preventDefault();choose('hold');return}
  if(mode!=='manual'||gamepad||!ready||planning)return
  if(['KeyW','KeyS','KeyA','KeyD','ArrowUp','ArrowDown','ArrowRight','ArrowLeft'].includes(e.code)){
    e.preventDefault()
    if(!e.repeat)pressed.add(e.code)
    panel.hidden=true
  }
}
window.onkeyup=e=>{if(pressed.delete(e.code)&&!pressed.size)send(zero)}
window.onblur=halt
window.onpagehide=halt
document.onvisibilitychange=()=>{if(document.hidden)halt()}
setInterval(()=>{
  if(mode!=='manual')return
  if(!ready||planning||!document.hasFocus()||Date.now()-lastState>750){halt();return}
  const axis=(a,b)=>Number(pressed.has(a))-Number(pressed.has(b))
  let axes=[axis('KeyW','KeyS'),axis('KeyD','KeyA'),axis('ArrowDown','ArrowUp'),axis('ArrowRight','ArrowLeft')]
  if(gamepad){
    const pad=Array.from(navigator.getGamepads()).find(p=>p&&p.mapping==='standard')
    $('modeTitle').textContent=pad?'手柄已连接 · 按住 LB 驾驶':'等待标准手柄连接'
    axes=pad?.buttons[4]?.pressed?[-pad.axes[1],pad.axes[0],pad.axes[3],pad.axes[2]].map(x=>Math.abs(x)<.16?0:x):zero
  }
  if(axes.some(Boolean)||lastSend){send(axes);lastSend=Number(axes.some(Boolean))}
},85)
async function pollState(){
  try{
    const s=await (await fetch('/state',{signal:AbortSignal.timeout(600)})).json()
    lastState=Date.now()
    ready=!!s.pose&&s.video
    $('manual').disabled=!ready||s.blocked
    const wait={goal:'等待目标匹配 · 悬停',path:'等待可用路径 · 悬停',depth:'路径未通过三维净空认证 · 悬停，请重新选点'}[s.plan_wait]
    $('source').textContent='仿真 '+s.run+' · '+(!ready?'等待定位或视频':s.blocked?'近场保护':wait?wait:s.axes.some(Boolean)?'驾驶中':s.auto?'自动巡检中':mode==='manual'?'手动就绪':'定点保持')
    $('source').style.color=ready&&!s.blocked&&!wait?'#52edce':'#ffbd57'
    if(!ready||s.blocked){if(mode==='manual')halt()}
    if(!s.pose){
      for(const k of ['depthRead','heading','speed','vertical','pitch','roll','current'])$(k).textContent='—'
      return
    }
    const depth=s.pose[2]
    $('depthRead').textContent=depth.toFixed(2)+' m'
    $('current').textContent=depth.toFixed(2)+' m'
    $('shallow').textContent=(depth-.5).toFixed(2)
    $('deep').textContent=(depth+.5).toFixed(2)
    const deg=x=>String((Math.round(s.pose[3]*180/Math.PI)+x+720)%360).padStart(3,'0')
    $('heading').textContent=deg(0)+'°'
    $('bearings').innerHTML=[-30,-15,0,15,30].map(x=>'<span>'+deg(x)+'</span>').join('')
    for(const k of ['speed','vertical','pitch','roll']){
      const angle=k==='pitch'||k==='roll'
      $(k).textContent=s[k].toFixed(angle?1:2)+(angle?'°':' m/s')
    }
  }catch{ready=false;$('source').textContent='仿真未连接';$('manual').disabled=true}
  finally{setTimeout(pollState,160)}
}
async function video(){
  const img=new Image()
  img.src='/frame.jpg?'+Date.now()
  try{
    await img.decode()
    $('camera').querySelector('img').src=img.src
    $('title').textContent='前视相机　·　左目'
  }catch{$('title').textContent='前视相机　·　信号中断'}
  setTimeout(video,150)
}
async function syncRoute(){
  if(!result||!target)return
  const v=['x','y','depth'].map(id=>$(id).valueAsNumber)
  if(!(v[2]>0)||!v.every(Number.isFinite))return
  try{
    const r=await fetch('/route?'+v.join(','))
    if(r.ok)applyRoute(await r.json())
  }catch{}
}
async function refreshMap(){
  try{
    const s=await (await fetch('/map')).json()
    if(!scene)$('depth').value=(-s.body[2]).toFixed(2)
    if(scene?.stamp!==s.stamp)lastMap=Date.now()
    $('plan').disabled=Date.now()-lastMap>2500||!ready
    $('mapTitle').firstChild.textContent=Date.now()-lastMap>2500?'地图暂停':'实时地图'
    scene=s
    center=s.origin.map((n,i)=>(n+s.limit[i])/2)
    states=Int8Array.from(atob(s.data),c=>c.charCodeAt(0))
    obstacles.length=0
    const [nx,ny,nz]=s.shape
    for(let i=0;i<states.length;i++)if(states[i]===1){
      const ijk=[Math.floor(i/(ny*nz)),Math.floor(i/nz)%ny,i%nz]
      obstacles.push(ijk.map((n,j)=>s.origin[j]+n*s.step))
    }
    resize()
    syncRoute()
  }catch{$('plan').disabled=true;$('mapTitle').firstChild.textContent='等待建图'}
  setTimeout(refreshMap,650)
}
$('manual').disabled=true
pollState()
video()
refreshMap()
