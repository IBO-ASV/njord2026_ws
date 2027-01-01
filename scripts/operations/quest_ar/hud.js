import * as T from './three.module.min.js'

const mint='#77f6cb', blue='#7cdcff', amber='#ffb66e', white='#edf6ff', muted='#9ab6cb'
function panel(parent,side,title,accent,upper=false) {
  const canvas=document.createElement('canvas')
  canvas.width=720
  canvas.height=504
  const c=canvas.getContext('2d')
  const map=new T.CanvasTexture(canvas)
  map.colorSpace=T.SRGBColorSpace
  const mesh=new T.Mesh(new T.PlaneGeometry(.56,.392),
    new T.MeshBasicMaterial({map,transparent:true,depthTest:false,depthWrite:false,toneMapped:false}))
  mesh.renderOrder=1000
  mesh.position.set(side*.54,upper ? .15 : -.27,-1.18)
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
  return {c,text,clear,map,mesh}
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
  const position=boat && new T.Vector3(...boat.slice(0,3))
  const forward=boat && new T.Vector3(Math.cos(boat[3]),Math.sin(boat[3]),0)
  if (boat && d.mapTF) {
    const inverse=new T.Quaternion(...d.mapTF.slice(3)).normalize().invert()
    position.sub(new T.Vector3(...d.mapTF.slice(0,3))).applyQuaternion(inverse)
    if (d.attitude) forward.set(1,0,0).applyQuaternion(new T.Quaternion(...d.attitude))
    forward.applyQuaternion(inverse)
  }
  const yaw=forward ? Math.atan2(forward.y,forward.x)*180/Math.PI : null
  text(d.survey||d.mapTF?'map':'odom',425,102,23,blue,true)
  const metrics=[['X',position?.x,2,' m'],['Y',position?.y,2,' m'],['Yaw',yaw,1,'°'],
    ['LAT',d.fix?.[0],6,'°'],['LON',d.fix?.[1],6,'°'],['HDG',d.heading,1,'°'],['BAT',d.battery,0,'%']]
  metrics.forEach(([name,value,precision,unit],i)=>{
    text(name,425,149+53*i,24,muted)
    text(Number.isFinite(value)?value.toFixed(precision)+unit:'—',492,149+53*i,28,white,true,209)
  })
}

function missionActions(key,refresh) {
  let tasks=[], index=0, ticket=null, busy=false, feedback='一覧を更新してください'
  let buttons=[], generation=0
  function reset() {
    generation++
    if(ticket) feedback=''
    ticket=null
  }
  async function send(action,execution) {
    if(busy) return
    if(action==='prev'||action==='next') {
      index=(index+(action==='next'?1:-1)+tasks.length)%tasks.length
      reset()
      feedback=''
      refresh()
      return
    }
    const task=tasks[index]?.id, token=ticket?.token
    reset()
    if(action==='cancel') {feedback='取り消しました';refresh();return}
    const current=generation
    busy=true
    feedback='通信中…'
    refresh()
    try {
      const res=await fetch('/mission',{method:'POST',headers:{Authorization:'Bearer '+key,'Content-Type':'application/json'},
        body:JSON.stringify({action,task,token,execution}),signal:AbortSignal.timeout(4500)})
      if(!res.ok) throw Error()
      const reply=await res.json()
      if(reply.error) feedback=reply.error
      else if(action==='list') {
        tasks=reply.tasks
        index=0
        feedback=tasks.length?'':'タスクなし'
      } else if(action==='prepare') {
        if(current!==generation) {feedback='確認を中止しました';return}
        ticket={token:reply.token,until:performance.now()+7000}
        feedback='AUTO開始を確認してください'
      } else feedback=(reply.accepted?'受付済み　':'拒否　')+reply.message
    } catch {feedback='応答不明。実行状態を確認してください'}
    finally {busy=false;refresh()}
  }
  function draw({c,text},d) {
    const m=d.mission, control=d.control, task=tasks[index]
    const active=m?.execution && m.state>=1 && m.state<=7
    const ready=m?.state===0 && d.preparation && control && !control.stop && !control.blocked && task?.enabled
    if(ticket && (!ready || performance.now()>ticket.until)) {
      reset()
      feedback='開始確認が無効になりました'
    }
    buttons=[]
    function button(x,y,w,label,action,enabled=true,color=mint) {
      c.fillStyle=enabled&&!busy?'#214553':'#172831'
      c.fillRect(x,y,w,62)
      text(label,x+12,y+42,29,enabled&&!busy?color:muted,true,w-22)
      if(enabled&&!busy) buttons.push({x,y,w,action,execution:m?.execution})
    }
    const selectable=m?.state===0 && !ticket && ['se2','pp'].includes(d.tracker)
    text(d.tracker?'通常航行':'受信待ち',20,273,26,muted,true,134)
    button(155,233,268,(d.tracker==='se2'?'● ':'')+'X  SE2 FF+P','se2',selectable,blue)
    button(435,233,265,(d.tracker==='pp'?'● ':'')+'Y  横移動PP','pp',selectable,blue)
    button(18,305,75,'◀','prev',tasks.length>1&&!ticket)
    button(475,305,75,'▶','next',tasks.length>1&&!ticket)
    button(565,305,135,'一覧更新','list',!ticket)
    text(task?task.name||task.id:'タスク選択',105,346,30,task&&!task.enabled?amber:white,true,360)
    if(ticket) {
      button(18,377,202,'取り消し','cancel')
      button(232,377,244,'AUTO確定','start',true,amber)
    } else {
      button(18,377,202,'AUTO開始','prepare',!!ready,amber)
      text(task?.id||'—',237,417,25,muted,true,226)
    }
    button(486,377,214,active?'停止→手動':'手動に戻す',active?'stop':'manual',!!active||!!m&&control?.mode===1,'#ffad96')
    text(feedback||(!task?.enabled?'利用不可':!ready?'開始条件待ち':'開始要求が可能です'),24,479,25,white,false,665)
  }
  return {draw,reset,tracker(action){
    if(buttons.some(b=>b.action===action)) send(action)
  },click(x,y){
    const button=buttons.find(b=>x>=b.x&&x<b.x+b.w&&y>=b.y&&y<b.y+62)
    if(button) send(button.action,button.execution)
  }}
}

function mission(panel,d,offset,adjusting,actions) {
  const {text,clear}=panel, m=d.mission, c=d.control
  clear()
  if (adjusting) {
    text('MAP → QUEST',30,134,39,mint,true)
    text('左スティック　視点を前後左右に移動',30,209,32)
    text('右スティック　左右で回転・上下で高さ',30,277,32)
    text('A  確定　　 B  取り消し',30,390,39,amber,true)
    return 0
  }
  const phases=['IDLE','VALIDATING','CONFIGURING','WAIT INPUT','WAIT AUTO','RUNNING','PAUSED','CANCELING','SUCCEEDED','FAILED','REJECTED']
  const health=['UNKNOWN','OK','DEGRADED','ERROR','STALE','DISABLED']
  const rows=[
    ['Task',m?.task], ['State',phases[m?.state]], ['Stage',m?.stage],
    ['Progress',m?.progress!=null?m.progress+'%':null],
    ['要求モード',['MANUAL','AUTO'][c?.mode]],['AUTO 許可',c?(c.auto?'許可':'不可'):null],
    ['実際の出力源',['停止','手動','自律','SBUS'][c?.source]],
    ['Execution',m?.execution],['Profile',m?.profile],
    ['Message',m?.message],
    ...[...new Set([...(c?.reasons||[]),...(m?.reasons||[])])].map(v=>['抑止理由',v]),
    ...(d.health||[]).map(([name,s,msg])=>[name,(health[s]||'—')+' '+msg])
  ]
  const lines=[]
  for(const [name,value] of rows) {
    let line='', label=name
    for(const char of String(value||'—').slice(0,500)) {
      if(panel.c.measureText(line+char).width>430) {lines.push([label,line]);label='';line=''}
      line+=char
    }
    lines.push([label,line])
  }
  const visible=actions?3:8
  const max=Math.max(0,lines.length-visible), first=Math.min(Math.round(offset),max)
  text(c?.stop?'緊急停止':!m?'未受信':'右スティック ↕',431,52,26,c?.stop||!m?amber:mint,true,240)
  lines.slice(first,first+visible).forEach(([name,v],i)=>{
    text(name,26,106+i*49,24,muted,false,215)
    text(v,253,106+i*49,26,white,false,430)
  })
  panel.c.fillStyle=mint
  const h=actions?147:398
  panel.c.fillRect(697,76+h*first/lines.length,5,h*visible/lines.length)
  actions?.draw(panel,d)
  return max
}

function video(panel,key,name,y,label) {
  const {c,map,text}=panel
  let last=-1
  const draw=img=>{
    c.clearRect(15,y,690,204)
    c.fillStyle='#06121dee'
    c.fillRect(15,y,690,204)
    text(label,32,y+110,30,blue,true)
    if (img) {
      const scale=Math.min(550/img.width,204/img.height)
      c.drawImage(img,400-img.width*scale/2,y,scale*img.width,scale*img.height)
    } else text('映像未受信',312,y+110,28,muted)
    map.needsUpdate=true
  }
  draw(null)
  let busy=false
  return async stamp=>{
    if (busy || last===stamp) return
    busy=true
    try {
      if (!stamp) draw(null)
      else {
        const r=await fetch('/'+name+'.jpg',{headers:{Authorization:'Bearer '+key},signal:AbortSignal.timeout(1200)})
        if (r.status!==200) throw Error()
        const image=await createImageBitmap(await r.blob())
        draw(image)
        image.close()
      }
      last=stamp
    } catch {draw(null);last=-1}
    finally {busy=false}
  }
}
// The toolbar and controller rays are both in viewer space.
function toolbar(camera,distance,top) {
  const canvas=document.createElement('canvas')
  canvas.width=900
  canvas.height=150
  const ctx=canvas.getContext('2d'), texture=new T.CanvasTexture(canvas)
  texture.colorSpace=T.SRGBColorSpace
  const mesh=new T.Mesh(new T.PlaneGeometry(.48,.08),
    new T.MeshBasicMaterial({map:texture,transparent:true,depthTest:false,depthWrite:false}))
  mesh.renderOrder=1010
  mesh.visible=false
  camera.add(mesh)
  const buttons=[['再位置合わせ',0,325],['近く',325,490],['遠く',490,655],['MR終了',655,900]]
  const ray=new T.Matrix4(), point=new T.Vector3(), dir=new T.Vector3()
  const beams=['left','right'].map((side,i)=>{
    const mat=new T.MeshBasicMaterial({color:i?blue:mint,transparent:true,opacity:.85,depthTest:false,depthWrite:false})
    const beam=new T.Mesh(new T.CylinderGeometry(.0015,.0015,1,6).rotateX(-Math.PI/2),mat)
    const tip=new T.Mesh(new T.SphereGeometry(.007),mat)
    beam.renderOrder=tip.renderOrder=1020
    camera.add(beam,tip)
    return {beam,tip}
  })
  const uv=new T.Vector2(), inverse=new T.Matrix4(), local=new T.Ray()
  let previous=''
  function hit(frame,source,viewer,visual) {
    if (!viewer || !source?.targetRaySpace) return -1
    const pose=frame.getPose(source.targetRaySpace,viewer)
    if (!pose) return -1
    ray.fromArray(pose.transform.matrix)
    point.setFromMatrixPosition(ray)
    dir.setFromMatrixColumn(ray,2).negate()
    if(dir.z>=-.001) return -1
    let length=(mesh.position.z-point.z)/dir.z
    let panelHit=false
    if (top.parent.visible) {
      top.updateMatrix()
      top.parent.updateMatrix()
      inverse.multiplyMatrices(top.parent.matrix,top.matrix).invert()
      local.set(point,dir).applyMatrix4(inverse)
      const t=-local.origin.z/local.direction.z
      if(t>0 && Number.isFinite(t)) {
        const p=local.origin.addScaledVector(local.direction,t)
        if(Math.abs(p.x)<.28 && Math.abs(p.y)<.196) {
          length=t
          panelHit=true
          uv.set((p.x/.56+.5)*720,(.5-p.y/.392)*504)
        }
      }
    }
    if(length<=0) return -1
    if(visual) {
      const {beam,tip}=visual
      const size=Math.min(length,3)
      beam.visible=tip.visible=true
      beam.position.copy(point).addScaledVector(dir,size/2)
      beam.quaternion.setFromRotationMatrix(ray)
      beam.scale.z=size
      tip.position.copy(point).addScaledVector(dir,size)
    }
    if(panelHit) return 4
    point.addScaledVector(dir,length)
    if(Math.abs(point.y-mesh.position.y)>.04) return -1
    const x=(point.x/.48+.5)*canvas.width
    return buttons.findIndex(([,left,right])=>x>=left && x<right)
  }
  function update(frame,viewer) {
    for(const {beam,tip} of beams) beam.visible=tip.visible=false
    mesh.visible=!!frame
    if (!frame) return
    mesh.position.set(0,-.34,-Number(distance.value))
    let mask=0
    for(const source of frame.session.inputSources) {
      const i=hit(frame,source,viewer,source.targetRayMode==='tracked-pointer'?beams[source.handedness==='right'?1:0]:null)
      if(i>=0) mask|=1<<i
    }
    const state=mask+'-'+distance.value
    if(previous===state) return
    previous=state
    ctx.clearRect(0,0,900,150)
    ctx.textAlign='center'
    for(const [i,[label,x,end]] of buttons.entries()) {
      const active=mask&(1<<i)
      ctx.fillStyle=active?mint:'#091c2df5'
      ctx.beginPath()
      ctx.roundRect(x+4,4,end-x-8,142,18)
      ctx.fill()
      ctx.fillStyle=active?'#031823':i===3?'#ffae95':white
      ctx.font='bold 43px system-ui'
      ctx.fillText(label,(x+end)/2,i===1||i===2?69:90)
      if(i===1||i===2) {
        ctx.font='30px system-ui'
        ctx.fillText(Number(distance.value).toFixed(2)+' m',(x+end)/2,118)
      }
    }
    texture.needsUpdate=true
  }
  return {update,hit,uv}
}

export function createHud(camera,key) {
  const group=new T.Group()
  camera.add(group)
  const left=panel(group,-1,'NETWORK',mint), right=panel(group,1,'NAV   /   XY',blue)
  const top=panel(group,-1,'MISSION CONTROL',mint,true)
  const cams=panel(group,1,'CAMERAS',blue,true)
  cams.clear()
  const front=video(cams,key,'front',68,'前方'), rear=video(cams,key,'rear',284,'後方')
  let scroll=0,limit=0,adjusting=false
  const distance=document.getElementById('distance')
  const actions=document.querySelector('meta[name="mission-control"]')?missionActions(key,()=>update()):null
  const bar=toolbar(camera,distance,top.mesh)
  distance.oninput=()=>{document.getElementById('meters').value=Number(distance.value).toFixed(2)+' m'}
  const range=document.getElementById('range')
  let state={},last=0,points,reset=false,moved=false
  const update=()=>{
    limit=mission(top,state,scroll,adjusting,actions)
    scroll=Math.min(scroll,limit)
    front(state.front);rear(state.rear)
    plot(right,document.getElementById('cloud').checked?state:{...state,cloud:[]},
    Number(range.value),!last,document.getElementById('survey').checked?points:null,reset,moved)
  }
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
    tracker(action) {
      if(!adjusting && !reset && group.visible) actions?.tracker(action)
    },
    adjust(value) {actions?.reset();adjusting=value;update()},
    scroll(y,dt) {
      const next=Math.max(0,Math.min(limit,scroll+y*dt*9))
      if (Math.round(scroll)!==Math.round(next)) mission(top,state,next,false,actions)
      scroll=next
    },
    walking(value) {moved=value;update()},
    realign(value) {reset=value;update()},
    draw(d,map) {points=map;state=d;last=performance.now();update()},
    select(event,viewer) {
      const i=bar.hit(event.frame,event.inputSource,viewer)
      if (i===4) {
        if (!adjusting) actions?.click(bar.uv.x,bar.uv.y)
        return 'mission'
      }
      if (i===3) return 'exit'
      if (i===1 || i===2) {
        if (i===1) distance.stepDown()
        else distance.stepUp()
        distance.oninput()
        return 'distance'
      }
      return 'recenter'
    },
    layout(frame,viewer) {
      const xr=!!frame
      group.visible=adjusting||reset||document.getElementById('hud').checked
      const depth=Number(distance.value)
      const scale=xr?1:Math.min(.68,camera.aspect*.5,depth*.57)
      group.scale.setScalar(scale)
      group.position.set(0,xr?0:.09*scale,1.18*scale-depth)
      bar.update(frame,viewer)
    }
  }
}
