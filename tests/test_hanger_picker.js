/* v3.1 hanger selection, order and confirmation checks without a renderer. */
"use strict";
const fs=require("node:fs"),vm=require("node:vm"),assert=require("node:assert/strict"),path=require("node:path");
const root=path.resolve(__dirname,".."),nodes=new Map();
function node(text=""){return {textContent:text,value:"",hidden:false,children:[],dataset:{},attributes:{},
  append(...items){this.children.push(...items);},replaceChildren(...items){this.children=items;},
  setAttribute(key,value){this.attributes[key]=value;},querySelector(){return null;},classList:{toggle(){}}};}
const scope={assert,$:id=>{if(!nodes.has(id))nodes.set(id,node());return nodes.get(id);},element:(_tag,text)=>node(text),
  state:{stage:"configure",pipes:[],specs:[{id:"metal_9",label:"9 mm"}],spec_parameter_templates:{}},
  inspected:0,busy:false,modelReady:true,partDrafts:new Map(),status:"",document:{querySelectorAll:()=>[]},
  setStatus(message){scope.status=message;},renderList(){},renderParameters(){},renderControls(){},schedule(){}};
vm.createContext(scope);
for(const file of ["endpoint-picker.js","hanger-picker.js"])vm.runInContext(fs.readFileSync(path.join(root,"pipe_ui/static",file),"utf8"),scope,{filename:file});
vm.runInContext(`
  endpointDraft={candidates:[
    {id:'a',name:'A',kind:'point',point:[0,0,0]},
    {id:'b',name:'B',kind:'point',point:[100,0,0]},
    {id:'g1',name:'G1',kind:'point',point:[40,10,0]},
    {id:'g2',name:'G2',kind:'point',point:[80,20,0]}],double_clamps:[],pipes:[
      {pipe_id:'P1',pipe_spec:'metal_9',enabled:true,start_id:'a',goal_id:'b',hanger_state:'unset',hanger_ids:[],config:{}}]};
  endpointDisplayPipes();const pipe=endpointDraft.pipes[0];
  endpointControls();assert.equal($('plan').disabled,true,'unset cannot plan');
  setHangerState(pipe,'none');assert.equal(pipe.hanger_state,'none');endpointControls();assert.equal($('plan').disabled,false);
  activateHangerSelection(pipe);endpointSelect('g1');endpointSelect('g2');
  assert.equal(pipe.hanger_state,'selected');assert.deepEqual([...pipe.hanger_ids],['g1','g2']);
  endpointSelect('g1');assert.deepEqual([...pipe.hanger_ids],['g1','g2'],'duplicates do not change order');
  moveHanger(pipe,1,-1);assert.deepEqual([...pipe.hanger_ids],['g2','g1']);
  moveHanger(pipe,0,1);assert.deepEqual([...pipe.hanger_ids],['g1','g2']);
  const saved=endpointCapture();endpointAdopt({endpoint_draft:saved},true);endpointDisplayPipes();
  assert.equal(endpointDraft.pipes[0].hanger_state,'selected');assert.deepEqual([...endpointDraft.pipes[0].hanger_ids],['g1','g2']);
  const restored=endpointDraft.pipes[0];removeHanger(restored,0);assert.deepEqual([...restored.hanger_ids],['g2']);
  removeHanger(restored,0);assert.equal(restored.hanger_state,'unset');endpointControls();assert.equal($('plan').disabled,true);
  activateHangerSelection(restored);endpointSelect('a');assert.equal(restored.hanger_ids[0],'a','cross-role candidate is accepted');assert.match(status,/固定区冲突/);
  setHangerState(restored,'unset');assert.equal(restored.hanger_state,'unset');
  activateHangerSelection(restored);endpointSelect('g1');endpointSelect('g2');
  endpointDraft.double_clamps=[{name:'夹具AB',pipe_a:'P1',guardian_a:'G1',pipe_b:'P2',guardian_b:'other'}];
  removeHanger(restored,0);assert.deepEqual([...restored.hanger_ids],['g1','g2']);assert.match(status,/仍被双管夹/);
  setHangerState(restored,'none');assert.equal(restored.hanger_state,'selected');
  setHangerState(restored,'unset');assert.equal(restored.hanger_state,'selected');
  endpointDraft.double_clamps=[];setHangerState(restored,'unset');assert.deepEqual([...restored.hanger_ids],[]);
  setHangerState(restored,'none');assert.equal(restored.hanger_state,'none');
  activateHangerSelection(restored);endpointActivate(restored,'goal');assert.equal(hangerSelectionPipeId,null,'endpoint selection ends hanger mode');
  endpointDraft.candidates.push(
    {id:'legacy-ga',name:'GA',kind:'point',point:[50,0,0],legacy:true},
    {id:'fresh-ga',name:'GA',kind:'point',point:[60,10,0]},
    {id:'another-ga',name:'GA',kind:'point',point:[70,20,0]});
  restored.hanger_ids=['legacy-ga'];restored.hanger_state='selected';
  endpointDraft.double_clamps=[{name:'旧夹具',pipe_a:'P1',guardian_a:'GA',pipe_b:'P2',guardian_b:'GB'}];
  activateHangerSelection(restored);endpointSelect('fresh-ga');
  assert.deepEqual([...restored.hanger_ids],['legacy-ga','fresh-ga'],'same-named fresh point can be selected beside the legacy clamp binding');
  assert.equal(hangerPlannerBindings(restored.hanger_ids).get('fresh-ga'),'GA [fresh-ga]');
  removeHanger(restored,1);assert.deepEqual([...restored.hanger_ids],['legacy-ga'],'fresh same-name point is removable');
  endpointSelect('fresh-ga');removeHanger(restored,0);
  assert.deepEqual([...restored.hanger_ids],['legacy-ga','fresh-ga'],'fresh point cannot silently replace the referenced legacy identity');
  setHangerState(restored,'none');assert.equal(restored.hanger_state,'selected');
  setHangerState(restored,'unset');assert.deepEqual([...restored.hanger_ids],['legacy-ga','fresh-ga'],'clear keeps the referenced legacy hanger');
  endpointDraft.double_clamps=[];setHangerState(restored,'unset');
  assert.equal(restored.hanger_state,'unset');assert.deepEqual([...restored.hanger_ids],[],'unreferenced clear still works');
  restored.hanger_ids=['fresh-ga'];restored.hanger_state='selected';
  endpointDraft.double_clamps=[{name:'已有点夹具',pipe_a:'P1',guardian_a:'GA',pipe_b:'P2',guardian_b:'GB'}];
  activateHangerSelection(restored);endpointSelect('another-ga');
  assert.deepEqual([...restored.hanger_ids],['fresh-ga'],'selection cannot rename an existing nonlegacy clamp binding');
  endpointDraft.double_clamps=[{name:'同名点夹具',pipe_a:'P1',guardian_a:'GA [fresh-ga]',pipe_b:'P2',guardian_b:'GB'}];
  restored.hanger_ids=['fresh-ga','another-ga'];removeHanger(restored,1);
  assert.deepEqual([...restored.hanger_ids],['fresh-ga','another-ga'],'removal cannot rename a retained aliased clamp binding');
`,scope);
console.log("Hanger picker behavior checks passed");
