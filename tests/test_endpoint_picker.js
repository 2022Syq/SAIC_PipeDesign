/* Run with Node. Exercises the shipped browser code without CATIA or a renderer. */
"use strict";
const fs=require("node:fs"),vm=require("node:vm"),assert=require("node:assert/strict"),path=require("node:path");
const root=path.resolve(__dirname,".."),source=fs.readFileSync(path.join(root,"pipe_ui/static/endpoint-picker.js"),"utf8");
const elements=new Map();
function makeNode(text=""){
  return {value:"",hidden:false,textContent:text,children:[],attributes:{},dataset:{},style:{},open:false,
    get options(){return this.children;},showModal(){this.open=true;},close(){this.open=false;this.onclose?.();},focus(){},scrollIntoView(){},
    setAttribute(key,value){this.attributes[key]=value;},querySelector(){return null;},
    classList:{toggle(){}},replaceChildren(...items){this.children=items;},append(...items){this.children.push(...items);}};
}
function node(id){
  if(!elements.has(id))elements.set(id,makeNode());
  return elements.get(id);
}
const scope={assert,console,$:node,clone:obj=>JSON.parse(JSON.stringify(obj)),
  state:{stage:"configure",pipes:[],specs:[{id:"metal_9",label:"9 mm"}],spec_parameter_templates:{
    metal_9:[{label:"test",actual:9},{label:"固定卡扣",actual:"无"},{label:"实体外缘净距要求",actual:0,actual_key:"required_clearance"}],
    metal_12:[{label:"test",actual:12},{label:"固定卡扣",actual:"无"},{label:"实体外缘净距要求",actual:0,actual_key:"required_clearance"}]}},
  inspected:0,busy:false,modelReady:true,partDrafts:new Map(),status:"",
  setStatus(message){scope.status=message;},schedule(){},renderList(){},renderParameters(){},renderControls(){},
  project:p=>p,element:(_tag,text)=>makeNode(text),document:{querySelectorAll:()=>[]},dot:(a,b)=>a.reduce((sum,n,i)=>sum+n*b[i],0)};
vm.createContext(scope);vm.runInContext(source,scope,{filename:"endpoint-picker.js"});
vm.runInContext(fs.readFileSync(path.join(root,"pipe_ui/static/hanger-picker.js"),"utf8"),scope,{filename:"hanger-picker.js"});
vm.runInContext(`
  const realRenderCandidates=renderCandidates;renderCandidates=()=>{};
  endpointDraft={source:null,metadata:{},double_clamps:[],candidates:[
    {id:'a',name:'任意点',kind:'point',point:[0,0,0]},
    {id:'b',name:'任意点',kind:'point',point:[100,0,0]},
    {id:'same-coordinate',name:'同坐标',kind:'point',point:[0,0,0]},
    {id:'line',name:'直线',kind:'line',point:[0,0,0],direction:[0,-1,0]}
  ],pipes:[
    {pipe_id:'A',pipe_spec:'metal_9',enabled:true,start_id:null,goal_id:null,start_direction:null,goal_direction:null,clamp_segments:[{id:'first',name:'卡扣甲',entry_id:'a',exit_id:'b'}],config:{required_clearance:2}},
    {pipe_id:'B',pipe_spec:'metal_9',enabled:false,start_id:null,goal_id:null,start_direction:null,goal_direction:null,config:{}}
  ]};
  endpointDisplayPipes();
  assert.equal(state.pipes[0].start,null);
  assert.equal(state.pipes[0].parameters[0].actual,9);
  const readActual=label=>state.pipes[0].parameters.find(row=>row.label===label).actual;
  assert.equal(readActual('固定卡扣'),'卡扣甲');assert.equal(readActual('实体外缘净距要求'),2);
  endpointDraft.pipes[0].pipe_spec='metal_12';endpointDisplayPipes();
  assert.equal(state.pipes[0].parameters[0].actual,12);
  assert.equal(readActual('固定卡扣'),'卡扣甲');assert.equal(readActual('实体外缘净距要求'),2,'changing spec keeps legacy clearance');
  endpointDraft.pipes[0].config.engineering_parameters={required_clearance:4};endpointDisplayPipes();
  assert.equal(readActual('实体外缘净距要求'),4,'explicit engineering override takes precedence');
  assert.equal(state.spec_parameter_templates.metal_9[1].actual,'无','shared templates remain unchanged');
  endpointDraft.pipes[0].config.engineering_parameters={};endpointDisplayPipes();
  endpointSelect('a');
  assert.equal(selectedCandidateId,'a');
  assert.equal(endpointDraft.pipes[0].start_id,null,'view selection alone must not assign');
  endpointSlot={pipe_id:'A',end:'start'};endpointSelect('a');
  assert.equal(endpointDraft.pipes[0].start_id,'a');
  assert.equal(endpointDirty,true);
  endpointSlot={pipe_id:'B',end:'goal'};endpointSelect('a');
  assert.equal(endpointDraft.pipes[1].goal_id,null,'duplicate must preserve assignment');
  assert.equal(endpointDraft.pipes[0].start_id,'a');
  assert.match(status,/已用于/);
  endpointSelect('same-coordinate');
  assert.equal(endpointDraft.pipes[1].goal_id,'same-coordinate','distinct objects are not merged by coordinate');
  endpointSlot={pipe_id:'A',end:'goal'};
  const canvasHit=pickEndpointCandidate(100,0);assert.equal(canvasHit.id,'b');
  endpointSelect(canvasHit.id);assert.equal(endpointDraft.pipes[0].goal_id,'b');
  assert.equal(selectedCandidateId,'b','canvas and list share selected identity');
  state.pipes[0].edits={minimum_bend_radius:72};
  const payload=endpointCapture();assert.equal(payload.pipes[0].config.engineering_parameters.minimum_bend_radius,72);
  payload.pipes[0].config.engineering_parameters.minimum_bend_radius=99;
  assert.equal(endpointDraft.pipes[0].config.engineering_parameters.minimum_bend_radius,72,'request payload is independent');
  endpointAdopt({endpoint_draft:{source:null,pipes:[],candidates:[]}},false);
  assert.equal(endpointDraft.pipes.length,2,'unrelated job must preserve local edits');
  const saved=endpointCapture();endpointAdopt({endpoint_draft:saved},true);endpointDisplayPipes();
  assert.equal(endpointDirty,false);assert.equal(state.pipes[0].edits.minimum_bend_radius,72,'save/adopt preserves parameters');
  $('directionMode').value='axis';$('directionAxis').value='0,0,1';directionReversed=false;
  assert.deepEqual([...readEndpointDirection().vector],[0,0,1]);
  directionReversed=true;assert.equal(readEndpointDirection().vector[2],-1);
  $('directionMode').value='two_points';directionTarget={pipe_id:'A',end:'start'};directionPickedPointId='b';directionReversed=false;
  const twoPointStart=readEndpointDirection();assert.equal(twoPointStart.endpoint_id,'a');assert.equal(twoPointStart.point_id,'b');
  assert.deepEqual([...twoPointStart.vector],[1,0,0],'helper can be another occupied endpoint');
  directionReversed=true;assert.equal(readEndpointDirection().vector[0],-1);
  directionTarget={pipe_id:'A',end:'goal'};directionPickedPointId='a';directionReversed=false;
  assert.equal(readEndpointDirection().vector[0],-1,'new goals use endpoint to helper');
  directionReversed=true;assert.equal(readEndpointDirection().vector[0],1);
  directionTarget={pipe_id:'A',end:'start'};directionPickedPointId='same-coordinate';
  assert.throws(()=>readEndpointDirection(),/坐标重合/,'different identities at the same position cannot form a direction');
  directionPickedPointId='line';assert.throws(()=>readEndpointDirection(),/辅助点/);
  endpointCandidate('b').stale=true;directionPickedPointId='b';assert.throws(()=>readEndpointDirection(),/辅助点/);endpointCandidate('b').stale=false;
  $('directionMode').value='vector';assert.throws(()=>readEndpointDirection(),/请选择方向来源/,'manual XYZ mode is unavailable');
  endpointDraft.pipes[0].start_direction={mode:'vector',vector:[0.6,0.8,0]};
  openEndpointDirection('A','start');assert.equal($('directionMode').value,'legacy');
  assert.equal($('directionLegacyBox').hidden,false);assert.equal($('directionReverse').disabled,true);
  assert.deepEqual([...readEndpointDirection().vector],[0.6,0.8,0],'legacy vector remains unchanged and read-only');
  assert.equal(readEndpointDirection().mode,'vector','opening legacy vector does not change stored mode');
  bindEndpointControls();
  $('directionMode').value='two_points';$('directionMode').onchange();
  assert.equal(pickingDirectionPoint(),true);
  assert.equal($('directionEditor').hidden,false);
  endpointSelect('b');assert.equal(directionPickedPointId,null,'list clicks cannot assign a direction helper');
  endpointSelect(pickEndpointCandidate(100,0).id,{source:'model'});
  assert.equal(directionPickedPointId,'b');assert.equal(readEndpointDirection().point_id,'b');
  assert.equal(cancelDirectionEditor(),true);assert.equal($('directionEditor').hidden,true);
  assert.equal(endpointDraft.pipes[0].start_direction.mode,'vector','cancel preserves the saved direction');
  endpointDraft.pipes[0].goal_direction={mode:'two_points',endpoint_id:'b',point_id:'a',reversed:false,vector:[1,0,0]};
  openEndpointDirection('A','goal');
  assert.equal(readEndpointDirection().vector[0],1,'opening old goal preserves saved orientation');
  endpointSelect('b',{source:'model'});assert.match($('directionError').textContent,/重合/);
  assert.equal(directionPickedPointId,'a');
  endpointSelect(pickEndpointCandidate(0,0).id,{source:'model'});
  assert.equal(readEndpointDirection().point_order,'endpoint_to_helper');
  assert.equal(readEndpointDirection().vector[0],-1);
  $('directionReverse').onclick();assert.equal(readEndpointDirection().vector[0],1);
  $('directionConfirm').onclick();assert.equal(directionTarget,null);
  assert.equal(endpointPipe('A').goal_direction.point_order,'endpoint_to_helper');
  assert.equal(endpointPipe('A').goal_direction.reversed,true);
  openEndpointDirection('A','goal');activateClamp(endpointPipe('A'),endpointPipe('A').clamp_segments[0],'entry');
  assert.equal(directionTarget,null);assert.equal(clampTarget.port,'entry');
  openEndpointDirection('A','goal');assert.equal(clampTarget,null);
  endpointActivate(endpointPipe('B'),'start');assert.equal(directionTarget,null);
  openEndpointDirection('A','goal');endpointAdopt({endpoint_draft:endpointCapture(),stage:'configure'},true);
  assert.equal(directionTarget,null,'opening a project with reused IDs clears pending input');
  $('directionMode').value='line';$('directionLine').value='line';directionReversed=false;
  assert.equal(readEndpointDirection().vector[1],-1);
  directionReversed=true;assert.equal(readEndpointDirection().vector[1],1);
  endpointDraft.pipes[0].start_id=null;assert.equal(endpointOwner('a'),null,'clearing releases occupancy');
  endpointDraft.pipes[0].start_direction={mode:'two_points',endpoint_id:'a',point_id:'b',reversed:false,vector:[1,0,0]};
  endpointSlot={pipe_id:'A',end:'start'};endpointSelect('a');
  assert.equal(endpointDraft.pipes[0].start_direction,null,'assigning a changed endpoint clears its old two-point pairing');
  endpointDraft.pipes[0].start_direction={mode:'two_points',endpoint_id:'a',point_id:'b',reversed:false,vector:[1,0,0]};
  endpointCandidate('b').stale=true;renderEndpointPipes();
  function allText(node){return [node.textContent,...node.children.flatMap(allText)];}
  assert.ok(allText($('pipeList')).includes('重选方向'),'stale helper is visible in its pipe card');
  endpointCandidate('b').stale=false;selectedCandidateId='b';
  endpointDraft.pipes[0].start_direction={mode:'line',line_id:'line',vector:[0,1,0]};
  endpointCandidate('line').stale=true;renderEndpointPipes();
  assert.ok(allText($('pipeList')).includes('重选方向'),'stale direction is visible in its pipe card');
  renderCandidates=realRenderCandidates;renderCandidates();
  const selectedButton=$('candidateList').children.find(node=>node.attributes['aria-pressed']==='true');
  assert.equal(selectedButton.dataset.candidateId,'b','list highlights the canvas-selected candidate');
  assert.equal($('candidateList').children.length,3,'same-coordinate points remain separately available');
  endpointDraft.binding_refresh={retained:0,legacy_retained:1,stale:2,removed_unused:1};renderCandidates();
  assert.match($('referenceBindingStatus').textContent,/失效绑定需重新选择，不能用于规划/);
  assert.match($('referenceBindingStatus').textContent,/旧工程坐标已保留，不代表新来源已确认/);
`,scope);

// Check that the entering arrow finishes at GOAL; the leaving arrow starts at START.
const lines=[];scope.ctx={beginPath(){},moveTo(x,y){lines.push(["move",x,y]);},lineTo(x,y){lines.push(["line",x,y]);},stroke(){},closePath(){},fill(){}};
vm.runInContext("endpointArrow([100,20,0],[0,-1,0],true,'red')",scope);
assert.deepEqual(lines.slice(0,2),[["move",100,50],["line",100,20]]);
lines.length=0;vm.runInContext("endpointArrow([100,20,0],[0,-1,0],false,'red')",scope);
assert.deepEqual(lines.slice(0,2),[["move",100,20],["line",100,-10]]);

// Both browser scripts must parse, and the browser bindings must use this same selector.
const app=fs.readFileSync(path.join(root,"pipe_ui/static/app.js"),"utf8");
new vm.Script(app,{filename:"app.js"});
assert.match(app,/endpointSelect\(last\.candidate\.id,\{scroll:true,source:"model"\}\)/);
const html=fs.readFileSync(path.join(root,"pipe_ui/static/index.html"),"utf8");
assert.match(html,/value="two_points">两点确定方向/);
assert.doesNotMatch(html,/id="direction[XYZ]"|value="vector"/,'new/edit dialog has no manual XYZ inputs');
assert.doesNotMatch(html,/id="directionPoint"/,'direction helper uses model selection rather than a dropdown');
assert.match(html,/<section id="directionEditor"/);
assert.doesNotMatch(html,/<dialog id="directionDialog"/);

// Even a single recommended Part must be explicitly selected by the engineer.
scope.referenceCalls=[];scope.job=async(action,args)=>{
  scope.referenceCalls.push({action,args});
  return {source:{path:'arbitrary.CATPart',label:'任意文件名'},scopes:[
    {id:'part',label:'任意Part',document:'arbitrary.CATPart',tree_path:'Part',recommended:true},
    {id:'set',label:'任意Part / 几何集',document:'arbitrary.CATPart',tree_path:'Part/HybridBodies/1:集合',recommended:false}]};
};
(async()=>{
  await vm.runInContext("inspectReferenceSource({path:'arbitrary.CATPart'})",scope);
  assert.deepEqual(scope.referenceCalls.map(call=>call.action),['reference_sources']);
  assert.equal(node('referenceDialog').open,true);
  assert.equal(node('referenceScopeList').children[0].children[0].checked,false,'a recommendation is not a source assignment');
  assert.equal(node('referenceScopeList').children[1].dataset.depth,'1','nested geometrical sets display below their Part');
  scope.state.environment_source_path='assembly.CATProduct';vm.runInContext('endpointControls()',scope);
  assert.equal(node('environmentReferences').hidden,false,'CATIA environment source can be explicitly reused');
  scope.state.environment_source_path='flat.igs';vm.runInContext('endpointControls()',scope);
  assert.equal(node('environmentReferences').hidden,true,'flattened exchange geometry cannot supply native references');
  console.log("Endpoint picker behavior checks passed");
})().catch(error=>{console.error(error);process.exitCode=1;});
