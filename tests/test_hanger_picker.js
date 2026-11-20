/* Ordered clamp segment editing checks without a renderer. */
"use strict";
const fs=require("node:fs"),vm=require("node:vm"),assert=require("node:assert/strict"),path=require("node:path");
const root=path.resolve(__dirname,".."),nodes=new Map();
function node(text=""){return {textContent:text,value:"",hidden:false,children:[],dataset:{},attributes:{},
  append(...items){this.children.push(...items);},replaceChildren(...items){this.children=items;},
  setAttribute(key,value){this.attributes[key]=value;},querySelector(){return null;},classList:{toggle(){}}};}
const scope={assert,crypto:require("node:crypto"),$:id=>{if(!nodes.has(id))nodes.set(id,node());return nodes.get(id);},element:(_tag,text)=>node(text),
  state:{stage:"configure",pipes:[],specs:[{id:"metal_9",label:"9 mm"}],spec_parameter_templates:{}},
  inspected:0,busy:false,modelReady:true,partDrafts:new Map(),status:"",document:{querySelectorAll:()=>[]},
  setStatus(message){scope.status=message;},renderList(){},renderParameters(){},renderControls(){},schedule(){}};
vm.createContext(scope);
for(const file of ["endpoint-picker.js","hanger-picker.js"])vm.runInContext(fs.readFileSync(path.join(root,"pipe_ui/static",file),"utf8"),scope,{filename:file});
vm.runInContext(`
  endpointDraft={candidates:[
    {id:'a',name:'任意点',kind:'point',point:[0,0,0]},
    {id:'b',name:'任意点',kind:'point',point:[100,0,0]},
    {id:'coincident',name:'别名',kind:'point',point:[0,0,0]},
    {id:'x',name:'任意点',kind:'point',point:[50,0,0]}],double_clamps:[],pipes:[
      {pipe_id:'P',pipe_spec:'metal_9',enabled:true,start_id:'a',goal_id:'b',clamp_segments:[],config:{}}]};
  endpointDisplayPipes();const pipe=endpointDraft.pipes[0];
  endpointControls();assert.equal($('plan').disabled,false,'empty clamp list can plan');
  addClamp(pipe);assert.equal(clampTarget.port,'entry');assert.equal(clampTargetLabel(),'P · 卡扣1 · A 入口');
  const first=pipe.clamp_segments[0];endpointSelect('a');assert.equal(clampTarget.port,'exit');
  endpointControls();assert.match($('planBlocker').textContent,/P 卡扣1 缺少 B 出口/);
  const partial=endpointCapture();assert.equal(partial.pipes[0].clamp_segments[0].exit_id,null);
  endpointSelect('coincident');assert.match(status,/重合/);assert.equal(first.exit_id,null);
  endpointSelect('b');assert.equal(clampTarget,null);assert.equal(clampLength(first),100);
  endpointControls();assert.equal($('plan').disabled,false);
  activateClamp(pipe,first,'exit');endpointSelect('x');assert.equal(clampLength(first),50);
  swapClamp(first);assert.equal(first.entry_id,'x');assert.equal(first.exit_id,'a');
  addClamp(pipe);const second=pipe.clamp_segments[1];endpointSelect('a');endpointSelect('b');
  assert.notEqual(first.id,second.id);
  moveClamp(pipe,1,-1);assert.deepEqual(pipe.clamp_segments.map(s=>s.id),[second.id,first.id]);
  moveClamp(pipe,0,1);assert.deepEqual(pipe.clamp_segments.map(s=>s.id),[first.id,second.id]);
  const saved=endpointCapture();endpointAdopt({endpoint_draft:saved},true);endpointDisplayPipes();
  const restored=endpointDraft.pipes[0];assert.equal(restored.clamp_segments[0].entry_id,'x');
  endpointCandidate('x').stale=true;endpointControls();assert.match($('planBlocker').textContent,/卡扣1 A 入口 来源已失效/);
  endpointCandidate('x').stale=false;
  removeClamp(restored,1);assert.deepEqual(restored.clamp_segments.map(s=>s.id),[first.id]);
  endpointDraft.pipes.push({...restored,pipe_id:'P2',clamp_segments:[{...first}]});
  const pairBox=element('div');renderPairControl(pairBox,restored,restored.clamp_segments[0]);
  assert.equal(endpointDraft.double_clamps.length,0,'equal local IDs never generate an implicit pair');
  const picker=pairBox.children[0];picker.value='0';picker.onchange();
  assert.equal(endpointDraft.double_clamps.length,1);assert.equal(endpointDraft.double_clamps[0].pipe_b,'P2');
  removeClamp(restored,0);assert.match(status,/解除/);assert.equal(restored.clamp_segments.length,1);
  const unlinkBox=element('div');renderPairControl(unlinkBox,restored,restored.clamp_segments[0]);
  unlinkBox.children[1].onclick();removeClamp(restored,0);assert.equal(restored.clamp_segments.length,0);
  endpointControls();assert.equal($('plan').disabled,false);
  addClamp(restored);endpointActivate(restored,'goal');assert.equal(clampTarget,null);
`,scope);
console.log("Clamp picker behavior checks passed");
