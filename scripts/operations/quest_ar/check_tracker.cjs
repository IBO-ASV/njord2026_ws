// Exercise Mission Control's trigger targets and keyboard without a headset.
const assert = require('node:assert/strict')
const fs = require('node:fs')
const vm = require('node:vm')
const hud = fs.readFileSync(__dirname+'/hud.js','utf8')
let finishInput
const requests=[], labels=[]
const ctx = vm.createContext({
  crypto:require("node:crypto").webcrypto,mint:1,blue:2,white:3,amber:4,muted:5,AbortSignal,performance,
  fetch:async (url,req)=>{
    const request=JSON.parse(req.body)
    requests.push(request)
    if(request.action==='list') return {ok:true,json:async()=>({tasks:[{id:'task1',enabled:true},{id:'task4',enabled:true}]})}
    if(request.action==='preview') return {ok:true,json:async()=>({points:[[request.task,0,0]]})}
    if(request.action==='keyboard') return new Promise(resolve=>{
      finishInput=value=>resolve({ok:true,json:async()=>({value})})
    })
    return {ok:true,json:async()=>({accepted:true,message:'OK',value:'1.4'})}
  }
})
vm.runInContext(hud.slice(hud.indexOf('function missionActions'),hud.indexOf('function mission(')),ctx)
const state={mission:{state:0},tracker:{mode:'se2',revision:5,values:{
  reference_speed:.4,position_gain:.8,yaw_gain:1,lookahead:1
}}}
const panel={c:{fillRect(){},beginPath(){},arc(){},fill(){}},text(label){labels.push(String(label))},clear(){},mesh:{}}
const draw=()=>{actions.draw(panel,state);actions.drawDetails(panel)}
const actions=ctx.missionActions('test',draw)
const settle=()=>new Promise(resolve=>setImmediate(resolve))
vm.runInContext(hud.slice(hud.indexOf('function geoFrame'),hud.indexOf('const tiles=')),ctx)
async function run(){
  const boat={fix:[0,0],boat:[5,6,0,0]}
  assert.equal(ctx.geoFrame(boat),null)
  const local=ctx.geoFrame({...boat,heading:90}).local
  assert(Math.abs(local(['a',0,.001])[0]-116.32)<.01)
  assert(Math.abs(local(['b',.001,0])[1]-117.32)<.01)
  state.joyEnabled=true
  draw()
  actions.click(550,40)
  await settle()
  const joy=requests.pop()
  assert.equal(joy.action,'joy')
  assert.equal(joy.enabled,false)
  actions.click(620,332)
  await settle()
  assert.equal(actions.waypoints[0][0],'task1')
  actions.click(510,332)
  await settle()
  assert.equal(actions.waypoints[0][0],'task4')
  requests.length=0
  draw()
  actions.click(280,257)
  actions.click(230,466)
  await settle()
  assert.equal(requests.pop().action,'mppi')
  state.tracker.mode='mppi'
  draw()
  labels.length=0
  actions.click(600,260)
  assert(labels.some(s=>s.includes('reference_speed')))
  assert(!labels.some(s=>s.includes('yaw_gain')))
  actions.click(640,32,true)
  actions.click(280,257)
  actions.click(230,398)
  await settle()
  assert.equal(requests.pop().action,'pp')
  state.tracker.mode='pp'
  draw()
  actions.click(600,260)
  assert(panel.mesh.visible)
  actions.click(100,260,true) // PP lookahead
  const request=requests.pop()
  assert.equal(request.action,'keyboard')
  state.transitInput={id:request.inputId,value:'1.4'}
  draw()
  assert(labels.some(s=>s.includes('1.4▏')))
  actions.click(610,450,true)
  finishInput('1.4')
  await settle()
  assert.equal(requests.length,0)
  actions.click(610,450,true)
  await settle()
  const tune=requests.pop()
  assert.deepEqual([tune.action,tune.name,tune.revision,tune.value],['tune','lookahead',5,1.4])
  actions.click(100,190,true)
  assert.equal(requests.pop().name,'yaw_gain')
  finishInput('9')
  await settle()
  actions.click(610,450,true)
  assert.equal(requests.length,0)
  for(const invalidate of [()=>state.tracker.revision++,()=>state.mission.state=5]){
    actions.click(110,140,true)
    const {inputId}=requests.pop()
    invalidate()
    draw()
    assert.deepEqual(requests.pop(),{action:'dismiss',inputId})
    finishInput('0.3')
    await settle()
    actions.click(610,450,true)
    assert.equal(requests.length,0)
  }
  assert(!panel.mesh.visible)
  actions.click(280,257);actions.click(230,398)
  assert.equal(requests.length,0)
  console.log('PASS waypoint projection, selection, joy, dropdown, Ground keyboard preview, apply, range, revision and IDLE guards')
}
run().catch(e=>{console.error(e);process.exitCode=1})
