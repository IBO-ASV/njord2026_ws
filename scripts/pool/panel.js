function initPanel(context) {
  const root = context ? context.panelElement : document.body;
  const token = Array.from(crypto.getRandomValues(new Uint32Array(4))).join('-');
  root.innerHTML = `<style>
  .pool{height:100%;overflow:auto;background:#0e1924;color:#edf4fa;font:14px/1.55 system-ui}
  .pool main{max-width:1050px;margin:auto;padding:16px}
  .pool header{position:sticky;top:0;background:#132637;padding:12px;z-index:1;border-bottom:2px solid #408a93}
  .pool article{background:#192c3c;padding:16px;margin:14px 0;border-radius:10px}
  .pool h2{font-size:17px;margin:0 0 10px;color:#93e0db}
  .pool button,.pool input,.pool select{font:inherit;color:inherit;background:#102132;border:1px solid #607789;border-radius:6px;padding:7px;margin:4px}
  .pool button{cursor:pointer;background:#265569;font-weight:600}
  .pool button:hover{background:#386d82}.pool button:disabled{opacity:.45;cursor:default}
  .pool button.stop{background:#ad3546;float:right}.pool input[type=number]{width:105px}
  .pool .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(255px,1fr));gap:6px}
  .pool label{display:flex;justify-content:space-between;align-items:center;gap:8px;padding:4px 8px;background:#142534}
  .pool input[role=switch]{appearance:none;width:42px;height:24px;padding:2px;border-radius:20px;cursor:pointer}
  .pool input[role=switch]:before{display:block;content:"";background:white;width:18px;height:18px;border-radius:50%}
  .pool input[role=switch]:checked{background:#00847f}.pool input[role=switch]:checked:before{transform:translateX(18px)}
  .pool output,.pool code{display:block;white-space:pre-wrap;overflow-wrap:anywhere;color:#c3dae6}
  .pool .notice{color:#ffce84}.pool small{color:#bdd1de}
  </style><div class="pool"><header><button class="stop" data-act="stop">停止・MANUAL</button>
  <b>潮田公園　25 m プール</b><output id="live">接続確認中</output>
  <output id="reply" class="notice" aria-live="polite"></output></header>
  <main><article><h2>マッピング</h2><output id="sensors"></output>
  <button data-act="map">収録開始</button><button data-act="map_stop">収録終了・保存</button>
  <small>艇システム停止中に実施。保存完了まで端末を開いておく。</small></article>
  <article><h2>艇システムの起動設定</h2><div class="grid" id="switches"></div>
  <small>変更は次の起動時に反映。速度フィードバックは UM982 の速度を使用。</small>
  <code id="preview"></code><button data-act="launch">設定を確認して起動</button>
  <button data-act="shutdown">艇システム終了</button><output id="boat"></output></article>
  <article><h2>実験ログ</h2><output id="bag"></output><button data-act="record">rosbag 記録開始</button>
  <button data-act="finish">記録終了・保存</button><small>同定の CSV は試行ごとに自動保存。</small></article>
  <article><h2>ゲイン変更　MANUAL・中立</h2><div class="grid" id="gains"></div>
  <button data-act="get">現在値を取得</button><button data-act="set">一括適用・再取得</button>
  <small>上段の応答と再取得値を確認。再起動で設定ファイルの値に戻る。</small></article>
  <article><h2>システム同定　速度ステップ</h2>
  <div class="grid"><label>軸<select id="axis"><option value="x">X 前後 m/s</option>
  <option value="y">Y 左右 m/s</option><option value="yaw">Yaw 旋回 rad/s</option></select></label>
  <label>符号付き指令<input id="value" type="number" step=".01" placeholder="未設定"></label>
  <label>継続時間 s<input id="seconds" type="number" step=".1" min=".2" max="3" value="1"></label></div>
  <small>X ±0.30、Y ±0.20、Yaw ±0.25 以下。前後各1秒はゼロ指令。実行中はこの画面を開いたままにする。</small><br>
  <button data-act="auto">同定用 AUTO 要求</button><button data-act="step">1回実行</button></article>
  <article><h2>Waypoint 追従　GPS 1 → GPS 2</h2><output id="fix"></output>
  <button data-act="load">2点経路を読み込む</button><div id="points" class="grid"></div>
  <small>WGS84 緯度・経度。保存すると task1_skip_1_1 の2点を更新。両端と全経路の余裕を現地で確認。</small><br>
  <button data-act="save">2点を保存</button><button data-act="waypoint">保存済み経路を開始</button>
  </article></main></div>`;
  const $ = id => root.querySelector('#'+id);
  const names = {enable_thruster:'推進器・制御器',thruster_use_velocity_feedback:'速度フィードバック',
    enable_um982:'UM982',enable_um982_rtk:'RTK 補正',enable_lidar:'MID-360',enable_glim:'GLIM',
    enable_zed2i:'ZED 2i',enable_task_perception:'タスク認識',enable_nav2:'Nav2',enable_bms:'BMS',enable_sbus:'SBUS'};
  const gainNames = ['p.surge','p.sway','p.yaw','i.surge','d.surge','ff.surge','d.filter_tau_sec'];
  function field(parent, id, title, toggle=false) {
    const label = document.createElement('label');
    label.textContent = title;
    const input = document.createElement('input');
    input.id = id;
    input.type = toggle ? 'checkbox' : 'number';
    if(toggle) input.setAttribute('role','switch');
    else input.step='any';
    label.append(input);
    $(parent).append(label);
    return input;
  }
  const switches = Object.entries(names).map(([k,v])=>[k,field('switches',k,v,true)]);
  const gains = gainNames.map((k,i)=>['control.'+k,field('gains','gain'+i,k)]);
  const coords = [0,1].map(i=>['latitude','longitude'].map((k,j)=>field('points','p'+i+j,'GPS '+(i+1)+(j?' 経度':' 緯度'))));
  let latest, revision, points, lastGains, loadRequested=false, busy=false, alive=true;
  const options = ()=>Object.fromEntries(switches.map(([k,v])=>[k,v.checked]));
  async function call(action, extra={}) {
    const body = JSON.stringify({action,token,...extra});
    if (context) {
      const {result} = await context.callService('/pool/action',{parameters:[{name:'action',value:{type:4,string_value:body}}]});
      if (!result.successful) throw Error(result.reason);
      return result.reason;
    }
    const response = await fetch('/action',{method:'POST',headers:{'Content-Type':'application/json'},body,signal:AbortSignal.timeout(1800)});
    const text = await response.text();
    if (!response.ok) throw Error(text);
    return text;
  }
  async function preview(){
    try { $('preview').textContent = await call('preview',{options:options()}); }
    catch(e){ $('preview').textContent=e.message; }
  }
  switches.forEach(([,input])=>input.onchange=preview);
  function render(s) {
    if(!latest){ switches.forEach(([k,input])=>input.checked=s.options[k]); preview(); }
    latest=s;
    const c=s.control, m=s.mission;
    const mode=c ? [(c[0]?'AUTO要求':'MANUAL'),['ZERO','手動','自律','SBUS','同定'][c[1]],c[2]?'非常停止中':(c[3]?'AUTO許可':c[4].join(' '))].join(' / ') : 'Control 未接続';
    $('live').textContent = mode+(s.neutral?'・中立':'')+'　'+(m ? (m[0]===0?'IDLE':m.join(' ')):'Mission 未接続')+'\n'+
      (s.speed?'X / Y / Yaw　'+s.speed.map(v=>v.toFixed(3)).join(' / '):'速度未受信')+'　'+(s.running?'同定中 ':'')+s.note;
    $('sensors').textContent=s.mapping+'　'+Object.entries(s.sensors).map(([k,v])=>k+' '+(v?'受信':'—')).join('　');
    $('boat').textContent=(s.key_ok?'':'地上局の鍵なし　')+(s.um982?'':'UM982ポートなし　')+(s.boat?'起動処理中・稼働中　'+Object.keys(names).filter(k=>s.options[k]).map(k=>names[k]).join(' / '):'この画面からの起動なし')+'　UM982速度 '+(s.feedback?'受信':'—');
    $('bag').textContent=s.bag?[s.bag.state,s.bag.path,s.bag.message].join('　'):'記録ノード未接続';
    $('fix').textContent=s.position?'現在地　'+s.position.join(', '):'GNSS 未測位';
    const snapshot=JSON.stringify(s.gains);
    if(snapshot!==lastGains){
      gains.forEach(([k,input])=>input.value=s.gains[k]??'');
      lastGains=snapshot;
    }
    if(s.points && (loadRequested || revision!==s.revision)){
      points=s.points; revision=s.revision; loadRequested=false;
      points.forEach((p,i)=>{coords[i][0].value=p.latitude;coords[i][1].value=p.longitude;});
    }
  }
  async function poll(){
    if(!alive || busy)return;
    busy=true;
    try { const state=JSON.parse(await call('status')); if(alive)render(state); }
    catch(e){if(alive)$('live').textContent='通信断　'+e.message;}
    finally {busy=false;}
  }
  function number(input){
    if(!Number.isFinite(input.valueAsNumber))throw Error('数値を入力してください');
    return input.valueAsNumber;
  }
  let armed='';
  for(const btn of root.querySelectorAll('[data-act]')){
    btn.onclick=async()=>{
      const action=btn.dataset.act;
      const data={};
      try{
        if(action==='launch'){data.options=options(); if(data.options.enable_thruster)data.confirm='THRUSTER';}
        if(action==='set')data.previous=latest.gains;
        if(action==='set')data.gains=Object.fromEntries(gains.map(([k,input])=>[k,number(input)]));
        if(action==='step')Object.assign(data,{axis:$('axis').value,value:number($('value')),seconds:number($('seconds'))});
        if(action==='load')loadRequested=true;
        if(action==='get')lastGains=null;
        if(['save','waypoint'].includes(action)){
          if(!points)throw Error('先に2点経路を読み込んでください');
          data.revision=revision;
          data.points=points.map((p,i)=>({...p,latitude:number(coords[i][0]),longitude:number(coords[i][1])}));
        }
        const key=action+JSON.stringify(data);
        if(['launch','auto','step','waypoint','save','set'].includes(action)&&armed!==key){
          armed=key;
          $('reply').textContent=(data.confirm?'推進器 ON。':'')+btn.textContent+'　設定と周囲を確認し、5秒以内にもう一度押してください';
          setTimeout(()=>{if(armed===key){armed='';$('reply').textContent='確認期限切れ';}},5000);
          return;
        }
        armed='';
        btn.disabled=true;
        $('reply').textContent=await call(action,data);
      }catch(e){$('reply').textContent=e.message;}
      finally{btn.disabled=false;}
    };
  }
  if (context) {
    context.onRender = (_, done) => done();
    context.watch('currentFrame');
  }
  const timer=setInterval(poll,200);
  poll();
  return ()=>{alive=false;clearInterval(timer);root.replaceChildren();};
}
if(typeof module!=='undefined')module.exports={activate(ctx){ctx.registerPanel({name:'pool-console',initPanel});}};
else initPanel(null);
