// Test the XR controls without a headset or a ROS connection.
const assert = require('node:assert/strict')
const fs = require('node:fs')
const vm = require('node:vm')
const hud = fs.readFileSync(__dirname+'/hud.js','utf8')
const scene = fs.readFileSync(__dirname+'/scene.js','utf8')
const requests=[]
const ctx = vm.createContext({
  mint:1,blue:2,white:3,amber:4,muted:5,AbortSignal,performance,
  fetch:async (url,req)=>{
    requests.push(JSON.parse(req.body).action)
    return {ok:true,json:async()=>({accepted:true,message:'OK'})}
  }
})
vm.runInContext(hud.slice(hud.indexOf('function missionActions'),hud.indexOf('function mission(')),ctx)
const actions=ctx.missionActions('test',()=>{})
const draw=state=>actions.draw({c:{fillRect(){}},text(){}},{mission:{state},tracker:'se2'})
ctx.hud=actions
vm.runInContext('let adjusting=null,trackerHeld=true,aHeld=false,bHeld=false;'+
  scene.slice(scene.indexOf('function controllers('),scene.indexOf('let viewerSpace')),ctx)
const press=(x=false,y=false)=>ctx.controllers({session:{inputSources:[
  {handedness:'left',gamepad:{buttons:[,,,,{pressed:x},{pressed:y}]}}
]}})
const settle=()=>new Promise(resolve=>setImmediate(resolve))
async function run(){
  draw(0)
  press();press(false,true);await settle();press(false,true)
  press();press(true);await settle()
  actions.click(480,260);await settle()
  draw(5)
  press();press(true);actions.click(240,260)
  assert.deepEqual(requests,['pp','se2','pp'])
  console.log('PASS X/Y, held button, panel, running lock')
}
run().catch(e=>{console.error(e);process.exitCode=1})
