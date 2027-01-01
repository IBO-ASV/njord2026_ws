import * as T from './three.module.min.js'

const mint='#77f6cb', blue='#7cdcff', amber='#ffb66e', white='#edf6ff', muted='#9ab6cb'
function panel(parent,side,title,accent) {
  const canvas=document.createElement('canvas')
  canvas.width=720
  canvas.height=504
  const c=canvas.getContext('2d')
  const map=new T.CanvasTexture(canvas)
  map.colorSpace=T.SRGBColorSpace
  const mesh=new T.Mesh(new T.PlaneGeometry(.56,.392),
    new T.MeshBasicMaterial({map,transparent:true,depthTest:false,depthWrite:false,toneMapped:false}))
  mesh.renderOrder=1000
  mesh.position.set(side*.54,-.14,-1.18)
  mesh.rotation.y=-side*.38
  parent.add(mesh)
  function text(s,x,y,size=26,color=white,bold=false,max=660) {
    c.font=(bold?'bold ':'')+size+'px system-ui,sans-serif'
    c.fillStyle=color
    c.fillText(s,x,y,max)
  }
  function clear() {
    c.clearRect(0,0,720,504)
    c.beginPath()
    c.roundRect(2,2,716,500,30)
    c.fillStyle='rgba(4,18,32,.87)'
    c.fill()
    c.strokeStyle='#527386'
    c.lineWidth=2
    c.stroke()
    text(title,32,54,30,accent,true)
    map.needsUpdate=true
  }
  return {c,text,clear}
}

function network(panel,links,stale) {
  const {text,clear}=panel
  clear()
  text(stale?'受信停止':links.length?'ROS 2  /  PROBE':'監視データなし',447,53,24,stale?amber:muted,true,244)
  for(const [i,src] of ['ground','agx'].entries()) {
    const link=links.find(l=>l.src===src)
    const y=116+207*i
    const status=link?.status||'—'
    const q=link?.quality
    text(i?'AGX → Ground':'Ground → AGX',32,y,33,white,true)
    text(status,404,y,32,status==='OK'?mint:amber,true,282)
    text('RTT  '+(q?.rtt==null?'—':q.rtt.toFixed(1)+' ms'),32,y+48,29)
    text('Loss  '+(q?.loss==null?'—':q.loss.toFixed(1)+' %'),404,y+48,29)
    const layers=link?.layers||[]
    ;['L1','L2','L3','UDP','DDS','ROS 2'].forEach((label,j)=>{
      const value=layers[j]||'—', x=32+j*112
      text(label,x,y+97,23,muted)
      text(value,x,y+131,24,/NO |NOT |DOWN|FAILED|\?/.test(value)?amber:blue,true,101)
    })
  }
}

function plot(panel,d,range,stale,points,reset,moved) {
  const {c,text,clear}=panel
  clear()
  if(reset) {
    text('基準位置が変わりました',45,200,40,amber,true)
    text('元の位置と向きに戻り、',45,285,34)
    text('トリガーで位置を合わせてください。',45,340,34)
    return
  }
  const boat=d.boat, x=boat?.[0]??0, y=boat?.[1]??0
  const state=moved?'仮想移動中 · トリガーで戻る':(d.replay?'再生 · ':'')+(d.survey?(d.preview?'地図のみ':d.match?'ICP '+d.match.rmse+' m':'未照合'):d.demo?'DEMO':boat?'船体中心':d.cloud?.length||d.plan?.length||d.trail?.length?'odom 原点中心':'ROS データ待ち')
  text(stale?'受信停止':state,408,53,25,stale||d.demo||!boat?amber:mint,true)
  const scale=180/range
  c.save()
  c.translate(223,281)
  c.beginPath()
  c.arc(0,0,187,0,2*Math.PI)
  c.clip()
  c.strokeStyle='#365366'
  for (const r of [60,120,180]) {
    c.beginPath()
    c.arc(0,0,r,0,2*Math.PI)
    c.stroke()
  }
  c.fillStyle='#304d62'
  c.fillRect(-180,-1,360,2)
  c.fillRect(-1,-180,2,360)
  c.fillStyle='#b69eff'
  for(const [px,py] of points||[]) {
    if(Math.abs(y-py)<range && Math.abs(x-px)<range) c.fillRect((y-py)*scale,(x-px)*scale,2,2)
  }
  c.fillStyle=blue
  for(const [px,py] of d.cloud||[]) c.fillRect((y-py)*scale,(x-px)*scale,3,3)
  for(const [points,color] of [[d.plan,mint],[d.trail,amber]]) {
    c.strokeStyle=color
    c.lineWidth=5
    c.beginPath()
    for(const [px,py] of points||[]) c.lineTo((y-py)*scale,(x-px)*scale)
    c.stroke()
  }
  if(boat) {
    c.rotate(-boat[3])
    c.fillStyle=white
    c.beginPath()
    c.moveTo(0,-24); c.lineTo(14,15); c.lineTo(0,9); c.lineTo(-14,15)
    c.fill()
  }
  c.restore()
  text('+X',205,94,22,muted)
  text('半径 '+range+' m',450,126,27,muted)
  text('X   '+(boat?x.toFixed(1)+' m':'—'),450,186,29)
  text('Y   '+(boat?y.toFixed(1)+' m':'—'),450,231,29)
  text('Yaw  '+(boat?(boat[3]*180/Math.PI).toFixed(0)+'°':'—'),450,276,29)
  text('点群   '+(d.cloud?.length??'—'),450,352,26,blue)
  text('予定航路  '+(d.plan?.length?'●':'—'),450,399,26,mint)
  text('航跡       '+(d.trail?.length?'●':'—'),450,446,26,amber)
}

export function createHud(camera,key) {
  const group=new T.Group()
  camera.add(group)
  const left=panel(group,-1,'NETWORK',mint), right=panel(group,1,'NAV   /   XY',blue)
  const range=document.getElementById('range')
  let state={},last=0,points,reset=false,moved=false
  const update=()=>plot(right,document.getElementById('cloud').checked?state:{...state,cloud:[]},
    Number(range.value),!last,document.getElementById('survey').checked?points:null,reset,moved)
  range.onchange=update
  update()
  network(left,[],false)
  async function poll() {
    try {
      const res=await fetch('/network',{headers:{Authorization:'Bearer '+key},signal:AbortSignal.timeout(1500)})
      if(!res.ok) throw Error()
      network(left,await res.json(),false)
    } catch { network(left,[],true) }
    if(last && performance.now()-last>3000) {
      state={}; last=0; update()
    }
    setTimeout(poll,1000)
  }
  poll()
  return {
    walking(value) {moved=value;update()},
    realign(value) {reset=value;update()},
    draw(d,map) {points=map;state=d;last=performance.now();update()},
    layout(xr) {
      group.visible=reset||document.getElementById('hud').checked
      const scale=xr?1:Math.min(.78,camera.aspect*.52)
      group.scale.setScalar(scale)
      group.position.z=-1.18*(1-scale)
    }
  }
}
