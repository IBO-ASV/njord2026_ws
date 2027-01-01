import {createHud} from './hud.js'
import * as T from './three.module.min.js'

const $ = id => document.getElementById(id)
export async function start(key,report,previewPoints) {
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
world.add(survey)
let mapPoints
const boat = new T.Mesh(new T.ConeGeometry(.45,1.65,4).rotateX(-Math.PI/2),
                        material(T.MeshBasicMaterial,0xfff5cf))
// ROS X forward, Y left, Z up. The display feed carries yaw only.
const base = new T.Group()
for (const [axis,color] of [[[1,0,0],0xff4545],[[0,1,0],0x44ff70],[[0,0,1],0x47aaff]]) {
  base.add(new T.ArrowHelper(xyz(axis),new T.Vector3(),.85,color,.2,.13))
}
world.add(base)
const grid = new T.GridHelper(30,30,0x5aa3b7,0x5aa3b7)
grid.material.transparent = true
grid.material.opacity = .19
grid.material.depthWrite = false
world.add(...Object.values(layers), boat, grid)
// Keep simulated data identifiable even when immersive mode hides the HTML.
const label=document.createElement('canvas')
label.width=256
label.height=64
const ctx=label.getContext('2d')
ctx.fillStyle='#ffb15c'
ctx.font='bold 54px sans-serif'
ctx.fillText('DEMO', 26, 52)
const badge=new T.Sprite(new T.SpriteMaterial({map:new T.CanvasTexture(label),depthTest:false}))
badge.scale.set(3,.75,1)
world.add(badge)
const center = new T.Vector3()
let data = {}, last = 0, place = false
function draw(d) {
  hud.draw(d,mapPoints)
  data = d
  if (d.boat) {
    boat.position.copy(xyz(d.boat))
    boat.rotation.y = d.boat[3]
    base.position.copy(boat.position)
    base.rotation.y = d.boat[3]
    center.copy(boat.position)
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
  badge.visible=!!d.demo
  badge.position.copy(center)
  badge.position.y+=1.6
  grid.position.copy(center)
  if (!renderer.xr.isPresenting || $('mode').value === 'mini') world.position.copy(center).negate()
  visibility()
}
function visibility() {
  survey.visible=!!mapPoints && $("survey").checked
  base.visible = !!data.boat
  boat.visible = !!data.boat && !data.replay
  for (const [name,obj] of Object.entries(layers)) obj.visible = $(name).checked && !!data[name]?.length
  for (const m of materials) m.opacity = Number($('opacity').value)/100
}
document.querySelectorAll('input').forEach(el=>el.oninput=visibility)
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
    $('state').textContent = match+(mapPoints?'地図 '+mapPoints.length+' 点  /  ':'')+(d.demo?'DEMO  ·  ':'')+(d.replay?(d.boat?'収録 base_link':'収録 TF なし'):d.boat?'船体位置あり':'船体位置なし')+'  /  '+(d.cloud?.length||0)+' 点'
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
  grid.visible=mini
  if (mini) {
    anchor.position.addScaledVector(forward,1.05)
    anchor.position.y-=.42
    world.position.copy(center).negate()
  } else {
    world.position.copy(xyz(['x','y','z'].map(id=>Number($(id).value)))).negate()
  }
  place=false
}
let firstFrame=false, reset=false
const supported=await navigator.xr?.isSessionSupported('immersive-ar').catch(()=>false)
$('enter').disabled=!supported
$('hint').textContent=supported?'正面を向いて開始してください。トリガーで位置を合わせ直せます。':'3Dプレビューです。ARにはQuestのWebXR対応ブラウザとHTTPSまたはlocalhostが必要です。'
$('enter').onclick=async()=>{
  if ($('mode').value==='real' && [...document.querySelectorAll('#align input')].some(e=>!Number.isFinite(e.valueAsNumber))) {
    $('hint').textContent='視点の位置と正面方向を入力してください。'
    return
  }
  let session
  try {
    report('request')
    session=await navigator.xr.requestSession('immersive-ar',{optionalFeatures:['layers']})
    report('session-'+session.environmentBlendMode)
    if (session.environmentBlendMode==='opaque') throw Error('パススルーを利用できません')
    session.addEventListener('select',()=>{place=true;reset=false;hud.realign(false)})
    session.addEventListener('end',()=>{
      place=false
      reset=false
      hud.realign(false)
      report('end')
      if (firstFrame) $('hint').textContent='描画開始前にMRが終了しました。Groundの[Quest XR]ログを確認してください。'
      requestAnimationFrame(preview)
    })
    place=true
    firstFrame=true
    report('binding')
    await renderer.xr.setSession(session)
    report('ready')
    renderer.xr.getReferenceSpace().addEventListener('reset',()=>{
      // Re-anchoring a live full-scale overlay requires a known physical viewpoint.
      if (data.replay || data.demo || $('mode').value==='mini') {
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
    $('hint').textContent='ARを開始できません。'+e.message
  }
}
preview()
draw({})
poll()
renderer.setAnimationLoop((_,frame)=>{
  const pose=frame?.getViewerPose(renderer.xr.getReferenceSpace())
  if (pose && place) align(pose)
  anchor.visible=!reset && !place && last>0 && performance.now()-last<3000 && (!frame || !!pose)
  layers.cloud.material.size=frame?8:3
  survey.material.size=frame?5:3
  hud.layout(!!frame)
  renderer.render(scene,camera)
  if (pose && firstFrame) {
    firstFrame=false
    report('rendered')
  }
})
}
