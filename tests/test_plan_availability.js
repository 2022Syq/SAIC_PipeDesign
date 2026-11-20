/* Planning blockers and failed-part recovery use the shipped UI controls. */
"use strict";
const fs=require("node:fs"),vm=require("node:vm"),assert=require("node:assert/strict"),path=require("node:path");
const root=path.resolve(__dirname,".."),nodes=new Map();
const scope={assert,$:id=>{if(!nodes.has(id))nodes.set(id,{hidden:false,textContent:"",title:"",dataset:{},classList:{toggle(){}}});return nodes.get(id);},
  state:{stage:"configure",pipes:[],environment_parts:[]},busy:false,pending:null,modelReady:false,selectedPart:"2",partDrafts:new Map(),
  currentPart(){return scope.state.environment_parts.find(part=>part.id===scope.selectedPart);},partMode:()=>"hard",document:{querySelectorAll:()=>[]}};
vm.createContext(scope);
for(const file of ["endpoint-picker.js","hanger-picker.js"])vm.runInContext(fs.readFileSync(path.join(root,"pipe_ui/static",file),"utf8"),scope,{filename:file});
const app=fs.readFileSync(path.join(root,"pipe_ui/static/app.js"),"utf8");
vm.runInContext(app.slice(app.indexOf("function renderPartControls("),app.indexOf("function renderPartPanel(")),scope);
vm.runInContext(`
  endpointDraft={pipes:[{pipe_id:'PIPE_01',enabled:true,clamp_segments:[]}],candidates:[]};
  state.environment_parts=Array.from({length:9},(_,i)=>({id:String(i+1),label:'Sphere_'+String(i+1).padStart(2,'0'),status:i===1?'error':'ready'}));
  endpointControls();
  assert.equal($('plan').disabled,true,'one failed obstacle continues to block planning');
  assert.equal($('planBlocker').hidden,false);
  assert.match($('planBlocker').textContent,/Sphere_02/);
  assert.ok($('planBlocker').textContent.includes('8/9 已就绪'));
  assert.match($('planBlocker').textContent,/更新零件/);
  assert.equal($('plan').title,$('planBlocker').textContent);
  renderPartControls();
  assert.equal($('updatePart').disabled,false,'failed part can be updated through the existing recovery action');
  assert.equal($('partRuleMode').disabled,true,'failed geometry cannot edit obstacle rules');
  busy=true;renderPartControls();endpointControls();
  assert.equal($('updatePart').disabled,true);assert.match($('planBlocker').textContent,/后台操作/);
  busy=false;pending={};renderPartControls();assert.equal($('updatePart').disabled,true);pending=null;
  currentPart().status='loading';renderPartControls();endpointControls();
  assert.equal($('updatePart').disabled,true,'in-progress conversion cannot be replaced');
  assert.match($('planBlocker').textContent,/正在读取/);
  assert.doesNotMatch($('planBlocker').textContent,/转换失败/);
  currentPart().status='ready';modelReady=true;endpointControls();renderPartControls();
  assert.equal($('plan').disabled,false);assert.equal($('planBlocker').hidden,true);assert.equal($('plan').title,'');
  assert.equal($('updatePart').disabled,false);
  endpointDraft.pipes[0].clamp_segments=[{id:'c1',name:'卡扣1',entry_id:null,exit_id:null}];endpointControls();
  assert.equal($('plan').disabled,true);assert.match($('planBlocker').textContent,/PIPE_01.*卡扣1 缺少 A 入口/);
  endpointDraft.pipes[0].clamp_segments=[];partDrafts.set('2',{mode:'hard'});endpointControls();
  assert.equal($('plan').disabled,true);assert.match($('planBlocker').textContent,/1 个环境零件的约束未保存/);
  partDrafts.clear();endpointDraft.pipes[0].enabled=false;endpointControls();
  assert.equal($('plan').disabled,true);assert.match($('planBlocker').textContent,/勾选至少一根/);
  endpointDraft.pipes[0].enabled=true;state.environment_parts=[];modelReady=false;endpointControls();renderPartControls();
  assert.equal($('updatePart').disabled,true);assert.match($('planBlocker').textContent,/选择环境模型/);
  state.stage='edit';endpointControls();assert.equal($('planBlocker').hidden,true,'input blockers do not clutter result editing');
`,scope);
const html=fs.readFileSync(path.join(root,"pipe_ui/static/index.html"),"utf8");
assert.match(html,/id="planBlocker"[^>]*role="status"/);
assert.match(html,/id="plan"[^>]*aria-describedby="planBlocker"/);
console.log("Planning availability feedback checks passed");
