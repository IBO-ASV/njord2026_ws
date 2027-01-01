import {createHud} from './hud.js'
import * as T from './three.module.min.js'

const $ = id => document.getElementById(id)
export async function start(key,report,previewPoints) {
const sim=!!document.querySelector('meta[name="sim-vr"]')
const sessionMode=sim?'immersive-vr':'immersive-ar'
const canvas=document.createElement('canvas')
canvas.addEventListener('webglcontextcreationerror',e=>report('webgl-init',e.statusMessage))
const renderer = new T.WebGLRenderer({canvas,alpha:true,antialias:false})
renderer.domElement.addEventListener('webglcontextlost',()=>report('WebGL','描画を中断しました。ページを再読み込みしてください。'))
renderer.setClearColor(0, 0)
renderer.xr.enabled = true
renderer.xr.setFramebufferScaleFactor(.8)
renderer.xr.setReferenceSpaceType('local')
document.body.append(renderer.domElement)
const scene = new T.Scene(), camera = new T.PerspectiveCamera(48, 1, .03, 500)
scene.add(camera)
const hud = createHud(camera,key)
const anchor = new T.Group(), world = new T.Group()
scene.add(anchor)
anchor.add(world)
// ROS forward, left, up -> WebXR -Z, -X, +Y.
const xyz = ([x,y,z]) => new T.Vector3(-y,z,-x)
if(sim) {
  scene.background=new T.Color(0xb9d6e3)
  scene.fog=new T.Fog(0xb9d6e3,35,130)
  scene.add(new T.HemisphereLight(0xfff9ee,0x7f9fbc,2.2))
  $('walk').checked=true
  $('cloud').checked=false
  $('cloudName').textContent='障害物点群'
  $('z').value=3
  for(const id of ['x','y','yaw']) $(id).parentElement.hidden=true
}
let water, opponent
function harbor({buoys,walls}) {
  water=new T.Mesh(new T.PlaneGeometry(360,360),new T.MeshBasicMaterial({color:0x176279}))
  water.rotation.x=-Math.PI/2
  water.position.y=-.09
  opponent=new T.Mesh(new T.BoxGeometry(1.08,.6,2),new T.MeshStandardMaterial({color:0xff752e}))
  world.add(water,opponent)
  const surface=new T.MeshStandardMaterial({color:0xc39367})
  for(const [[x,y],[a,b]] of walls) {
    const pier=new T.Mesh(new T.BoxGeometry(.18,.48,Math.hypot(a-x,b-y)),surface)
    pier.position.copy(xyz([(x+a)/2,(y+b)/2,.14]))
    pier.rotation.y=Math.atan2(b-y,a-x)
    world.add(pier)
  }
  const shape=new T.CylinderGeometry(.12,.18,.68,16)
  for(const [x,y,mark] of buoys) {
    const color=mark==='RED'?0xfa4134:mark==='GREEN'?0x15d082:0xffca31
    const buoy=new T.Mesh(shape,new T.MeshStandardMaterial({color}))
    buoy.position.copy(xyz([x,y,.29]))
    world.add(buoy)
  }
}
const materials = []
function material(type, color, extra={}) {
  const m = new type({color,transparent:true,depthWrite:false,...extra})
  materials.push(m)
  return m
}
const layers = {
  cloud:new T.Points(new T.BufferGeometry(),material(T.PointsMaterial,0x64defe,{size:3,sizeAttenuation:false})),
  plan:new T.Line(new T.BufferGeometry(),material(T.LineBasicMaterial,0x7bffb8)),
  trail:new T.Line(new T.BufferGeometry(),material(T.LineBasicMaterial,0xffb15c))
}
const survey=new T.Points(new T.BufferGeometry(),material(T.PointsMaterial,0xb69eff,{size:3,sizeAttenuation:false}))
for (const dots of [survey,layers.cloud]) {
  dots.material.onBeforeCompile=shader=>{
    shader.fragmentShader=shader.fragmentShader.replace('#include <alphatest_fragment>',
      'if (distance(gl_PointCoord, vec2(0.5)) > 0.5) discard;')
  }
}
world.add(survey)
let splats
// Transparent points need far-to-near order. Both eyes share the head direction.
// Translation does not change this order, so rebuild only after a turn.
function orderSplats(geometry) {
  const xyz=geometry.attributes.position.array, count=xyz.length/3
  const indices=new T.BufferAttribute(new Uint32Array(count),1).setUsage(T.DynamicDrawUsage)
  const bins=new Uint16Array(count), offsets=new Uint32Array(4096)
  const previous=new T.Vector3(), direction=new T.Vector3(), view=new T.Matrix4()
  geometry.computeBoundingSphere()
  const {center,radius}=geometry.boundingSphere
  geometry.setIndex(indices)
  return function(_,scene,camera) {
    view.multiplyMatrices(camera.matrixWorldInverse,this.matrixWorld)
    const e=view.elements
    direction.set(e[2],e[6],e[10]).normalize()
    if (direction.dot(previous)>.9994) return
    previous.copy(direction)
    const scale=2047/Math.max(radius,.01), origin=2048-direction.dot(center)*scale
    const {x,y,z}=direction
    offsets.fill(0)
    for(let i=0,j=0;i<count;i++,j+=3) {
      const bin=Math.floor(origin+scale*(x*xyz[j]+y*xyz[j+1]+z*xyz[j+2]))
      bins[i]=bin
      offsets[bin]++
    }
    let start=0
    for(let i=0;i<offsets.length;i++) {
      const n=offsets[i]
      offsets[i]=start
      start+=n
    }
    for(let i=0;i<count;i++) indices.array[offsets[bins[i]]++]=i
    indices.needsUpdate=true
  }
}

function createSplats(buffer) {
  const count=buffer.byteLength/20
  if (!Number.isInteger(count) || count!==data.splats) throw Error('地図のデータ長が一致しません')
  const points=new Float32Array(count*3), colors=new Float32Array(count*3)
  const widths=new Float32Array(count), bytes=new Uint8Array(buffer), values=new DataView(buffer)
  const color=new T.Color()
  for(let i=0,j=0;i<count;i++,j+=20) {
    points[3*i]=-values.getFloat32(j+4,true)
    points[3*i+1]=values.getFloat32(j+8,true)
    points[3*i+2]=-values.getFloat32(j,true)
    widths[i]=values.getFloat32(j+12,true)
    color.setRGB(bytes[j+16]/255,bytes[j+17]/255,bytes[j+18]/255,T.SRGBColorSpace).toArray(colors,3*i)
  }
  const geometry=new T.BufferGeometry()
  geometry.setAttribute('position',new T.BufferAttribute(points,3))
  geometry.setAttribute('color',new T.BufferAttribute(colors,3))
  geometry.setAttribute('sigma',new T.BufferAttribute(widths,1))
  const m=material(T.PointsMaterial,0xffffff,{vertexColors:true,sizeAttenuation:false})
  m.onBeforeCompile=shader=>{
    shader.vertexShader='attribute float sigma;\n'+shader.vertexShader.replace('gl_PointSize = size;', `
      float projected = projectionMatrix[1][1] * scale * length(modelViewMatrix[0].xyz);
      gl_PointSize = clamp(5.0 * sigma * projected / max(.01, -mvPosition.z), 2.0, 72.0);
    `)
    shader.fragmentShader=shader.fragmentShader.replace('#include <alphatest_fragment>', `
      vec2 uvPoint = gl_PointCoord - 0.5;
      float r2 = dot(uvPoint,uvPoint);
      if (r2 > .25) discard;
      diffuseColor.a *= exp(-12.5*r2);
    `)
  }
  const obj=new T.Points(geometry,m)
  obj.onBeforeRender=orderSplats(geometry)
  return obj
}

let mapPoints
function axesAt(name,height) {
  const group=new T.Group()
  for (const [axis,color] of [[[1,0,0],0xff4545],[[0,1,0],0x44ff70],[[0,0,1],0x47aaff]]) {
    group.add(new T.ArrowHelper(xyz(axis),new T.Vector3(),.85,color,.2,.13))
  }
  const label=document.createElement('canvas')
  label.width=256;label.height=64
  const c=label.getContext('2d')
  c.fillStyle='#07111c';c.fillRect(0,0,256,64)
  c.fillStyle='white';c.font='bold 40px monospace';c.textAlign='center'
  c.fillText(name,128,46)
  const sprite=new T.Sprite(new T.SpriteMaterial({map:new T.CanvasTexture(label),depthTest:false}))
  sprite.position.y=height
  sprite.scale.set(.68,.17,1)
  group.add(sprite)
  world.add(group)
  return group
}
const base=axesAt('base_link',1.2), odom=axesAt('odom',.96), mapFrame=axesAt('map',1.44)
const boat=new T.Group()
base.add(boat)
// The AGX URDF uses fixed joints from base_link and box/cylinder visuals.
async function loadBoat() {
  const res=await fetch('/vessel.urdf',{headers:{Authorization:'Bearer '+key}})
  if(!res.ok) throw Error('URDF '+res.status)
  const doc=new DOMParser().parseFromString(await res.text(),'application/xml')
  const joints=new Map()
  for(const joint of doc.querySelectorAll('joint[type="fixed"]')) {
    if(joint.querySelector('parent').getAttribute('link')==='base_link')
      joints.set(joint.querySelector('child').getAttribute('link'),joint.querySelector('origin'))
  }
  const numbers=(el,k)=>el.getAttribute(k).trim().split(/\s+/).map(Number)
  for(const link of doc.querySelectorAll('link')) {
    const name=link.getAttribute('name'), origin=joints.get(name), visual=link.querySelector('visual')
    if(!visual || (!origin && name!=='base_link')) continue
    const box=visual.querySelector('box'), cylinder=visual.querySelector('cylinder')
    let geometry
    if(box) {
      const [x,y,z]=numbers(box,'size')
      geometry=new T.BoxGeometry(y,z,x)
    } else if(cylinder) {
      const r=Number(cylinder.getAttribute('radius'))
      geometry=new T.CylinderGeometry(r,r,Number(cylinder.getAttribute('length')),16)
    } else continue
    const object=new T.Mesh(geometry,sim?new T.MeshStandardMaterial({color:0x83effd}):
      new T.MeshBasicMaterial({color:0x55efff,wireframe:true}))
    object.name=name
    if(origin) {
      object.position.copy(xyz(numbers(origin,'xyz')))
      const [r,p,y]=numbers(origin,'rpy')
      object.rotation.set(-p,y,-r,'YXZ')
    }
    boat.add(object)
  }
  if(!boat.children.length) throw Error('URDF に表示可能な形状がありません')
}
loadBoat().catch(e=>report('URDF',e))
function orientationROS([x,y,z,w]) {
  return new T.Quaternion(-y,z,-x,w).normalize()
}
const grid = new T.GridHelper(30,30,0x5aa3b7,0x5aa3b7)
grid.material.transparent = true
grid.material.opacity = .19
grid.material.depthWrite = false
world.add(...Object.values(layers), grid)
// Keep simulated data identifiable even when immersive mode hides the HTML.
const label=document.createElement('canvas')
label.width=256
label.height=64
const ctx=label.getContext('2d')
ctx.fillStyle='#ffb15c'
ctx.font='bold 54px sans-serif'
ctx.fillText(sim?'SIM VR':'DEMO', 26, 52)
const badge=new T.Sprite(new T.SpriteMaterial({map:new T.CanvasTexture(label),depthTest:false}))
badge.scale.set(3,.75,1)
world.add(badge)
const center = new T.Vector3()
let data = {}, last = 0, place = false
const pins=new T.Group()
world.add(pins)
const peg=new T.CylinderGeometry(.065,.065,1.2,10)
const purple=new T.MeshBasicMaterial({color:0xbc92ff})
function drawPins(points){
  while(pins.children.length>points.length) {
    const pin=pins.children.at(-1), label=pin.children[0]
    pins.remove(pin)
    label.material.map.dispose()
    label.material.dispose()
  }
  points.forEach(([x,y,z,id],i)=>{
    let pin=pins.children[i]
    if(!pin){
      pin=new T.Mesh(peg,purple)
      const canvas=document.createElement('canvas')
      canvas.width=256;canvas.height=96
      const map=new T.CanvasTexture(canvas)
      map.colorSpace=T.SRGBColorSpace
      const label=new T.Sprite(new T.SpriteMaterial({map,transparent:true,depthWrite:false}))
      label.position.y=.76
      pin.add(label)
      pins.add(pin)
    }
    pin.position.copy(xyz([x,y,z+.6]))
    const label=pin.children[0]
    const w=Math.min(3,Math.max(.85,Math.hypot(x-data.boat[0],y-data.boat[1])*.085))
    label.scale.set(w,w*.375,1)
    if(pin.name!==id){
      pin.name=id
      const map=label.material.map,c=map.image.getContext('2d')
      c.fillStyle='#432470';c.fillRect(0,0,256,96)
      c.strokeStyle='#dcbeff';c.lineWidth=7;c.strokeRect(3,3,250,90)
      c.textAlign='center';c.font='bold 60px system-ui';c.fillStyle='#fff'
      c.fillText(id,128,70,230)
      map.needsUpdate=true
    }
  })
}
function draw(d) {
  data = d
  drawPins(hud.draw(d,mapPoints))
  if (d.demo && !last) $('walk').checked=true
  mapFrame.visible=!!(d.survey || d.mapTF)
  odom.visible=!d.survey || !!d.match
  if (d.mapTF) {
    mapFrame.position.copy(xyz(d.mapTF))
    mapFrame.quaternion.copy(orientationROS(d.mapTF.slice(3)))
  }
  const origin=d.match?.pose || [0,0,0,0]
  odom.position.copy(xyz(origin))
  odom.rotation.y=origin[3]
  if (d.boat) {
    base.position.copy(xyz(d.boat))
    if(d.attitude) base.quaternion.copy(odom.quaternion).multiply(orientationROS(d.attitude))
    else base.rotation.y=d.boat[3]
    center.copy(base.position)
  }
  for (const [name,obj] of Object.entries(layers)) {
    if (!d[name]?.length) continue
    obj.geometry.dispose()
    obj.geometry = new T.BufferGeometry().setFromPoints(d[name].map(xyz))
  }
  // The bounds of a single scan change even with a stationary LiDAR.
  if ((!d.boat || d.replay) && mapPoints) {
    if (d.pool25) center.copy(xyz([12.933/2,24.907/2,0]))
    else survey.geometry.boundingBox.getCenter(center)
  } else if (!d.boat) {
    const layer = ['trail','plan','cloud'].find(k=>d[k]?.length)
    if (layer) {
      layers[layer].geometry.computeBoundingBox()
      layers[layer].geometry.boundingBox.getCenter(center)
    }
  }
  if(sim && d.harbor && !water) harbor(d.harbor)
  if(opponent) {
    opponent.visible=!!d.opponent
    if(d.opponent) {
      opponent.position.copy(xyz(d.opponent))
      opponent.rotation.y=d.opponent[3]
    }
  }
  badge.visible=sim || !!d.demo
  badge.position.copy(center)
  badge.position.y+=1.6
  grid.position.copy(center)
  if (!renderer.xr.isPresenting || $('mode').value === 'mini') world.position.copy(center).negate()
  visibility()
}
function visibility() {
  const gaussian=splats && $('gaussian').checked
  survey.visible=!!mapPoints && $('survey').checked && !gaussian
  if (splats) splats.visible=$('survey').checked && gaussian
  base.visible = !!data.boat
  boat.visible = $('model').checked
  for (const [name,obj] of Object.entries(layers)) obj.visible = $(name).checked && !!data[name]?.length
  for (const m of materials) m.opacity = Number($('opacity').value)/100
}
$('dots').onchange=$('gaussian').onchange=async()=>{
  $('survey').checked=true
  if ($('gaussian').checked && !splats) {
    $('dots').disabled=$('gaussian').disabled=true
    $('hint').textContent='ZED 2i の着色点群を読み込み中…'
    try {
      const response=await fetch('/splats',{headers:{Authorization:'Bearer '+key},signal:AbortSignal.timeout(12000)})
      if (!response.ok) throw Error('地図を取得できません '+response.status)
      splats=createSplats(await response.arrayBuffer())
      world.add(splats)
      report('splats')
    } catch(e) {$('dots').checked=true;report('splats-error',e);return}
    finally {$('dots').disabled=$('gaussian').disabled=false}
  }
  $('hint').textContent=$('gaussian').checked?'ZED 2i 着色点 '+data.splats+' 点。未着色の領域は表示しません。':'丸い点で表示しています。'
  visibility()
}
document.querySelectorAll('input').forEach(el=>el.addEventListener('input',visibility))
$('mode').onchange=()=>{ $('align').hidden = $('mode').value !== 'real' }
const axes=['x','y','z','yaw']
const startPose=[1.739,-2.249,1.569,82.54]
const viewpoints=[startPose,[0,0,1.6,90],[12.933,0,1.6,90],[12.933,24.907,1.6,-90],[0,24.907,1.6,-90]]
function fill(prefix,pose) {
  axes.forEach((id,i)=>$(prefix+id).value=pose[i])
}
$('pool').onchange=()=>fill('',viewpoints[$('pool').selectedIndex])
$('resetSeed').onclick=async()=>{
  const seed=axes.map(id=>$('s'+id).valueAsNumber)
  if (!seed.every(Number.isFinite)) return $('result').textContent='4項目を入力してください'
  try {
    const r=await fetch('/initial',{method:'POST',headers:{Authorization:'Bearer '+key},
      body:JSON.stringify(seed),signal:AbortSignal.timeout(3000)})
    if (!r.ok) throw Error(r.status)
    $('result').textContent='初期値を適用しました'
  } catch(e) { $('result').textContent='適用できませんでした '+e.message }
}
let feedStatus
async function poll() {
  try {
    const res = await fetch('/state',{headers:{Authorization:'Bearer '+key},signal:AbortSignal.timeout(1500)})
    if (!res.ok) throw Error(res.status===403?'QRコードを読み直してください':'受信停止')
    const d = await res.json()
    if(d.survey && !mapPoints) {
      if (previewPoints) mapPoints=previewPoints
      else {
        const response=await fetch('/map',{headers:{Authorization:'Bearer '+key},signal:AbortSignal.timeout(5000)})
        if(!response.ok) throw Error('地図の取得に失敗')
        mapPoints=await response.json()
      }
      survey.geometry.setFromPoints(mapPoints.map(xyz))
      if (mapPoints[0]?.length===6) {
        const rgb=mapPoints.flatMap(p=>new T.Color().setRGB(p[3]/255,p[4]/255,p[5]/255,T.SRGBColorSpace).toArray())
        survey.geometry.setAttribute('color',new T.Float32BufferAttribute(rgb,3))
        survey.material.color.set(0xffffff)
        survey.material.vertexColors=true
        survey.material.needsUpdate=true
      }
      survey.geometry.computeBoundingBox()
      $('frame').textContent=d.replay?'25 m · 収録再生':'MAP'
      $('mapControl').hidden=false
      $('splatControl').hidden=!d.splats
      if (d.replay) $('model').checked=false
      $('walk').checked=!!(d.replay || (d.preview && !d.canSeed))
      $('cloudName').textContent=d.replay?'Livox 再生':'Livox 点群'
      if (d.pool25) {
        $('pool').hidden=false
        if (d.replay) {
          // The recorded eye point is almost coincident with the survey rig.
          viewpoints.push([1.35,-5.22,2.15,82.54])
          $('pool').add(new Option('再生・機材の後方 3 m'))
          $('pool').selectedIndex=viewpoints.length-1
        }
        $('pool').onchange()
      }
      $('seed').hidden=!d.canSeed
      fill('s',d.initial || (d.pool25?startPose:[0,0,0,0]))
    }
    draw(d)
    const status = d.survey?'survey':d.boat||d.cloud?.length||d.plan?.length||d.trail?.length?'live':'empty'
    if (feedStatus!==status) report('data-'+status)
    feedStatus=status
    last = performance.now()
    const match=d.match?'ICP '+d.match.rmse+' m · '+Math.round(d.match.overlap*100)+'% / ':d.survey?(d.preview?'地図のみ / ':'未照合 / '):''
    const count=splats?.visible?d.splats:mapPoints?.length
    $('state').textContent = match+(count?'地図 '+count+' 点  /  ':'')+(d.demo?'DEMO  ·  ':'')+(d.replay?(d.boat?'収録 base_link':'収録 TF なし'):d.boat?'船体位置あり':'船体位置なし')+'  /  '+($('cloud').checked?(d.cloud?.length||0)+' 点':sim?'障害物点群 非表示':'Livox 非表示')
  } catch (e) {
    if(feedStatus!=='failed') report('data',e)
    feedStatus='failed'
    $('state').textContent=e.message
  } finally { setTimeout(poll,200) }
}
function preview() {
  anchor.position.set(0,0,0)
  anchor.rotation.set(0,0,0)
  anchor.scale.setScalar(1)
  world.position.copy(center).negate()
  grid.visible=true
  camera.position.set(12,18,22)
  camera.lookAt(0,0,0)
  renderer.setSize(innerWidth,innerHeight)
  camera.aspect=innerWidth/innerHeight
  camera.updateProjectionMatrix()
}
window.onresize=()=>{if (!renderer.xr.isPresenting) preview()}
function align(pose) {
  const p=pose.transform.position, q=pose.transform.orientation
  const forward=new T.Vector3(0,0,-1).applyQuaternion(new T.Quaternion(q.x,q.y,q.z,q.w))
  forward.y=0
  if (forward.length()<.1) return
  forward.normalize()
  const mini=$('mode').value==='mini'
  anchor.position.set(p.x,p.y,p.z)
  anchor.rotation.y=Math.atan2(-forward.x,-forward.z) - (mini?0:Number($('yaw').value)*Math.PI/180)
  anchor.scale.setScalar(mini?1/30:1)
  grid.visible=sim || mini
  if (mini) {
    anchor.position.addScaledVector(forward,1.05)
    anchor.position.y-=.42
    world.position.copy(center).negate()
  } else if(sim) {
    world.position.copy(center).negate()
    world.position.z-=5
    world.position.y-=Number($('z').value)
  } else {
    world.position.copy(xyz(['x','y','z'].map(id=>Number($(id).value)))).negate()
  }
  place=false
  moved=false
  hud.walking(false)
}
let lastFrame=0, moved=false
const heading=new T.Vector3(), orientation=new T.Quaternion()
function walk(frame,pose,dt) {
  if ((!adjusting && !$('walk').checked) || $('mode').value!=='real') return
  for (const source of frame.session.inputSources) {
    if (source.handedness!=='left' || !source.gamepad) continue
    const axes=source.gamepad.axes
    const [x,y]=axes.length>=4?[axes[2],axes[3]]:axes
    const magnitude=Math.hypot(x,y)
    if (!(magnitude>.18)) continue
    const q=pose.transform.orientation
    heading.set(0,0,-1).applyQuaternion(orientation.set(q.x,q.y,q.z,q.w))
    heading.y=0
    if (heading.length()<.1) return
    heading.normalize()
    const step=(adjusting ? .4 : 1.5)*dt*(Math.min(magnitude,1)-.18)/(.82*magnitude)
    // Translate the displayed scene opposite the desired horizontal motion.
    anchor.position.x+=step*(heading.z*x+heading.x*y)
    anchor.position.z+=step*(heading.z*y-heading.x*x)
    if (!adjusting && !moved) {moved=true;hud.walking(true);report('walk')}
    return
  }
}
let adjusting=null, aHeld=false, bHeld=false
const up=new T.Vector3(0,1,0), pivot=new T.Vector3()
function finishAdjustment(cancel=false) {
  if (adjusting && cancel) {
    anchor.position.copy(adjusting.position)
    anchor.rotation.y=adjusting.yaw
  }
  adjusting=null
  hud.adjust(false)
}
function controllers(frame,pose,dt) {
  const pad=Array.from(frame.session.inputSources).find(s=>s.handedness==='right')?.gamepad
  if (!pad) {
    if (adjusting) finishAdjustment(true)
    aHeld=bHeld=false
    return
  }
  const a=pad.buttons[4]?.pressed, b=pad.buttons[5]?.pressed
  if (a && !aHeld && anchor.visible && $('mode').value==='real') {
    if (adjusting) finishAdjustment()
    else {
      adjusting={position:anchor.position.clone(),yaw:anchor.rotation.y}
      hud.adjust(true)
    }
  }
  if (b && !bHeld && adjusting) finishAdjustment(true)
  aHeld=a; bHeld=b
  const x=pad.axes[2]||0, y=pad.axes[3]||0
  if (!adjusting) {
    if (Math.abs(y)>.2) hud.scroll(y,dt)
    return
  }
  if (Math.abs(y)>.2) anchor.position.y-=y*dt*.35
  if (Math.abs(x)>.2) {
    const angle=-x*dt*.45
    pivot.copy(pose.transform.position)
    anchor.position.sub(pivot).applyAxisAngle(up,angle).add(pivot)
    anchor.rotation.y+=angle
  }
}
let viewerSpace, firstFrame=false, reset=false
const supported=await navigator.xr?.isSessionSupported(sessionMode).catch(()=>false)
$('enter').disabled=!supported
$('hint').textContent=supported?'正面を向いて開始してください。トリガーで位置を合わせ直せます。':'3Dプレビューです。ARにはQuestのWebXR対応ブラウザとHTTPSまたはlocalhostが必要です。'
if(sim) $('hint').textContent=supported?'SIM VR · 左スティックで移動、再位置合わせで船体の近くに戻ります':'VRにはWebXR対応ブラウザとHTTPSまたはlocalhostが必要です'
$('enter').onclick=async()=>{
  if ($('mode').value==='real' && [...document.querySelectorAll('#align input')].some(e=>!Number.isFinite(e.valueAsNumber))) {
    $('hint').textContent='視点の位置と正面方向を入力してください。'
    return
  }
  let session
  try {
    report('request')
    session=await navigator.xr.requestSession(sessionMode,{optionalFeatures:['layers']})
    report('session-'+session.environmentBlendMode)
    if (!sim && session.environmentBlendMode==='opaque') throw Error('パススルーを利用できません')
    session.addEventListener('select',event=>{
      const action=hud.select(event,viewerSpace)
      if(action==='exit') session.end().catch(e=>report('exit',e))
      if(action==='recenter') {
        finishAdjustment()
        place=true
        reset=false
        hud.realign(false)
      }
    })
    session.addEventListener('end',()=>{
      finishAdjustment()
      place=false
      reset=false
      hud.realign(false)
      hud.walking(false)
      viewerSpace=null
      report('end')
      if (firstFrame) $('hint').textContent='描画開始前にXRが終了しました。Groundの[Quest XR]ログを確認してください。'
      requestAnimationFrame(preview)
    })
    place=true
    firstFrame=true
    viewerSpace=await session.requestReferenceSpace('viewer')
    report('binding')
    await renderer.xr.setSession(session)
    report('ready')
    renderer.xr.getReferenceSpace().addEventListener('reset',()=>{
      finishAdjustment()
      // Re-anchoring a live full-scale overlay requires a known physical viewpoint.
      if (sim || data.replay || data.demo || $('mode').value==='mini') {
        place=true
        report('reference-realign')
        return
      }
      reset=true
      place=false
      hud.realign(true)
      report('reference-reset')
    })
  } catch(e) {
    report('XR',e)
    if (session) await session.end().catch(()=>{})
    $('hint').textContent=sessionMode+' を開始できません。'+e.message
  }
}
preview()
draw({})
poll()
renderer.setAnimationLoop((time,frame)=>{
  const dt=Math.max(0,Math.min(.05,(time-lastFrame)/1000))
  lastFrame=time
  const pose=frame?.getViewerPose(renderer.xr.getReferenceSpace())
  if (pose && place) align(pose)
  anchor.visible=!reset && !place && last>0 && performance.now()-last<3000 && (!frame || !!pose)
  if (pose) controllers(frame,pose,dt)
  if (pose && anchor.visible) walk(frame,pose,dt)
  layers.cloud.material.size=frame?8:3
  survey.material.size=frame?5:3
  hud.layout(frame,viewerSpace)
  renderer.render(scene,camera)
  if (pose && firstFrame) {
    firstFrame=false
    report('rendered')
  }
})
}
