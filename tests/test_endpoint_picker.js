/* Run with Node. Exercises the shipped browser code without CATIA or a renderer. */
"use strict";
const fs=require("node:fs"),vm=require("node:vm"),assert=require("node:assert/strict"),path=require("node:path");
const root=path.resolve(__dirname,".."),source=fs.readFileSync(path.join(root,"pipe_ui/static/endpoint-picker.js"),"utf8");
const elements=new Map();
function makeNode(text=""){
  return {value:"",hidden:false,textContent:text,children:[],attributes:{},dataset:{},
    setAttribute(key,value){this.attributes[key]=value;},querySelector(){return null;},
    classList:{toggle(){}},replaceChildren(...items){this.children=items;},append(...items){this.children.push(...items);}};
}
function node(id){
  if(!elements.has(id))elements.set(id,makeNode());
  return elements.get(id);
}
const scope={assert,console,$:node,clone:obj=>JSON.parse(JSON.stringify(obj)),
  state:{stage:"configure",pipes:[],specs:[{id:"metal_9",label:"9 mm"}],spec_parameter_templates:{
    metal_9:[{label:"test",actual:9},{label:"固定挂点",actual:"无"},{label:"实体外缘净距要求",actual:0,actual_key:"required_clearance"}],
    metal_12:[{label:"test",actual:12},{label:"固定挂点",actual:"无"},{label:"实体外缘净距要求",actual:0,actual_key:"required_clearance"}]}},
  inspected:0,busy:false,modelReady:true,partDrafts:new Map(),status:"",
  setStatus(message){scope.status=message;},schedule(){},renderList(){},renderParameters(){},renderControls(){},
  project:p=>p,element:(_tag,text)=>makeNode(text),document:{querySelectorAll:()=>[]},dot:(a,b)=>a.reduce((sum,n,i)=>sum+n*b[i],0)};
vm.createContext(scope);vm.runInContext(source,scope,{filename:"endpoint-picker.js"});
vm.runInContext(`
  const realRenderCandidates=renderCandidates;renderCandidates=()=>{};
  endpointDraft={source:null,metadata:{},double_clamps:[],candidates:[
    {id:'a',name:'任意点',kind:'point',point:[0,0,0]},
    {id:'b',name:'任意点',kind:'point',point:[100,0,0]},
    {id:'same-coordinate',name:'同坐标',kind:'point',point:[0,0,0]},
    {id:'line',name:'直线',kind:'line',point:[0,0,0],direction:[0,-1,0]}
  ],pipes:[
    {pipe_id:'A',pipe_spec:'metal_9',enabled:true,start_id:null,goal_id:null,start_direction:null,goal_direction:null,config:{required_clearance:2,required_hangers:[{name:'挂点甲',point:[50,0,0]}]}},
    {pipe_id:'B',pipe_spec:'metal_9',enabled:false,start_id:null,goal_id:null,start_direction:null,goal_direction:null,config:{}}
  ]};
  endpointDisplayPipes();
  assert.equal(state.pipes[0].start,null);
  assert.equal(state.pipes[0].parameters[0].actual,9);
  const readActual=label=>state.pipes[0].parameters.find(row=>row.label===label).actual;
  assert.equal(readActual('固定挂点'),'挂点甲');assert.equal(readActual('实体外缘净距要求'),2);
  endpointDraft.pipes[0].pipe_spec='metal_12';endpointDisplayPipes();
  assert.equal(state.pipes[0].parameters[0].actual,12);
  assert.equal(readActual('固定挂点'),'挂点甲');assert.equal(readActual('实体外缘净距要求'),2,'changing spec keeps legacy clearance');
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
  $('directionMode').value='vector';$('directionX').value='';$('directionY').value='0';$('directionZ').value='0';
  assert.throws(()=>readEndpointDirection(),/请填写/);
  $('directionX').value='0';assert.throws(()=>readEndpointDirection(),/不能全部为 0/);
  $('directionX').value='Infinity';assert.throws(()=>readEndpointDirection(),/有限数值/);
  $('directionMode').value='line';$('directionLine').value='line';directionReversed=false;
  assert.equal(readEndpointDirection().vector[1],-1);
  directionReversed=true;assert.equal(readEndpointDirection().vector[1],1);
  endpointDraft.pipes[0].start_id=null;assert.equal(endpointOwner('a'),null,'clearing releases occupancy');
  endpointDraft.pipes[0].start_direction={mode:'line',line_id:'line',vector:[0,1,0]};
  endpointCandidate('line').stale=true;renderEndpointPipes();
  function allText(node){return [node.textContent,...node.children.flatMap(allText)];}
  assert.ok(allText($('pipeList')).includes('重选方向'),'stale direction is visible in its pipe card');
  renderCandidates=realRenderCandidates;renderCandidates();
  const selectedButton=$('candidateList').children.find(node=>node.attributes['aria-pressed']==='true');
  assert.equal(selectedButton.dataset.candidateId,'b','list highlights the canvas-selected candidate');
  assert.equal($('candidateList').children.length,3,'same-coordinate points remain separately available');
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
assert.match(app,/if\(!last\.moved&&last\.candidate&&state\.stage==="configure"\)\{endpointSelect\(last\.candidate\.id/);
console.log("Endpoint picker behavior checks passed");
