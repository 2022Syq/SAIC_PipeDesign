/* Behavioral regression for the shipped multi-drag state machine, no renderer. */
"use strict";
const fs=require('node:fs'),vm=require('node:vm'),assert=require('node:assert/strict'),path=require('node:path');
const root=path.resolve(__dirname,'..'),elements=new Map(),storage=new Map();
function node(id){if(!elements.has(id))elements.set(id,{value:'',hidden:false,children:[],addEventListener(){},append(...items){this.children.push(...items);},replaceChildren(...items){this.children=items;}});return elements.get(id);}
const route={pipe_id:'TEST',route_version:'v1',path:[[0,0,0],[600,0,0]],stations:[0,600],editLimits:[30,570],fixedIntervals:[],editor_waypoints:[],
  editGeometry:[{type:'line',start:[0,0,0],end:[600,0,0],length:600,startStation:0}],
  components:[{kind:'aluminum',start_s:0,end_s:600,path:[[0,0,0],[600,0,0]]}]};
const scope={assert,console,structuredClone,$:node,crypto:require('node:crypto').webcrypto,
  localStorage:{getItem:k=>storage.get(k)||null,setItem:(k,v)=>storage.set(k,v),removeItem:k=>storage.delete(k)},
  state:{stage:'edit',routes:[route],pipes:[]},selected:0,pending:null,picked:{index:0,point:[150,0,0],station:150},preview:null,previewComponents:null,
  gesture:null,busy:false,activeAction:null,setStatus(){},schedule(){},renderControls(){},
  element:()=>node('element'+Math.random()),request(){},job(){},pointMark(){}};
vm.createContext(scope);
for(const name of ['interaction.js','v24.js'])vm.runInContext(fs.readFileSync(path.join(root,'pipe_ui/static',name),'utf8'),scope,{filename:name});
vm.runInContext(`
 schedule=()=>{};
 bindV24Controls();
 commitDrag([3,0,0]);commitDrag([0,5,0]);commitDrag([0,0,7]);
 assert.equal(pending.points.length,1);assert.deepEqual(Array.from(pending.points[0].point),[153,5,7]);
 const firstId=pending.points[0].id;
 picked={index:0,point:[280,0,0],station:280};commitDrag([0,-5,0]);
 assert.equal(pending.points.length,2);assert.deepEqual(Array.from(pending.points[0].point),[153,5,7]);
 $('undoEdit').onclick();assert.equal(pending.points.length,1);
 assert.deepEqual(Array.from(pending.points[0].point),[153,5,7]);
 persistEditDraft();pending=null;editUndo=[];$('restoreEditDraft').onclick();
 assert.equal(pending.points[0].id,firstId);assert.deepEqual(Array.from(pending.points[0].point),[153,5,7]);
 assert.equal(preview,null);assert.deepEqual(Array.from(visibleWaypoints()[0].point),[153,5,7]);
 state.routes[0].route_version='v2';offerDraftRecovery();assert.equal($('draftRecovery').hidden,true);
 console.log('v2.4 XYZ accumulation, multi-point, undo, draft restore and preview checks passed');
`,scope);

const app=fs.readFileSync(path.join(root,'pipe_ui/static/app.js'),'utf8');
const progressSource=app.match(/function updateProgress\(jobInfo=currentJob\)\{[\s\S]*?\n\}/)?.[0];
const terminalSource=app.match(/function optimizationTerminalMessage\(result,errorMessage=""\)\{[\s\S]*?\n\}/)?.[0];
assert.ok(progressSource&&terminalSource,'optimization progress handlers are present');
vm.runInContext(progressSource+'\n'+terminalSource,scope,{filename:'optimization-progress.js'});
scope.busy=true;scope.activeAction='optimize';
scope.updateProgress({status:'running',progress:{message:'正在检查第 3 个候选'}});
assert.equal(node('optimizationProgress').textContent,'正在检查第 3 个候选');
scope.updateProgress({status:'done',result:{message:'候选已通过整根校核，请比较预览后接受或放弃'}});
assert.equal(node('optimizationProgress').textContent,'候选已通过整根校核，请比较预览后接受或放弃');
scope.updateProgress({status:'error',message:'未找到可行路线'});
assert.equal(node('optimizationProgress').textContent,'全线重新规划未完成：未找到可行路线');
scope.busy=false;scope.activeAction=null;scope.updateProgress();
assert.equal(node('optimizationProgress').textContent,'全线重新规划未完成：未找到可行路线','idle polling leaves the terminal optimization message intact');
assert.equal(scope.optimizationTerminalMessage({result:{message:'已接受局部优化，并保存路线与成本清单'}}),
  '已接受局部优化，并保存路线与成本清单');
assert.equal(scope.optimizationTerminalMessage(null,'已取消局部优化'),'优化操作未完成：已取消局部优化');
assert.match(app,/optimizationProgress"\)\.textContent=optimizationTerminalMessage\(result,errorMessage\)/,
  'job cleanup assigns an explicit final optimization message');
scope.state.optimization_candidate={report:{before_length_mm:600,after_length_mm:601,before_bends:12,after_bends:4,
  waypoint_max_error_mm:0.08,before_hose_ratio:.4,after_hose_ratio:.5,stage:'快速少弯搜索',elapsed_seconds:2,
  all_warnings_after_count:1,
  warnings_after:['缺少铝套尺寸']}};
scope.renderV24Controls();
assert.match(node('optimizationSummary').textContent,/快速少弯搜索/);
assert.match(node('optimizationSummary').textContent,/途径点最大误差 0\.080 mm/);
assert.match(node('optimizationSummary').textContent,/上限 0\.1 mm/);
assert.match(node('optimizationSummary').textContent,/1 项提醒：缺少铝套尺寸/);
vm.runInContext(`
 pending={kind:'batch',points:[{id:'draft',station:150,point:[150,10,0]}],remove_ids:[]};
 let requestArgs=null;job=(name,args)=>{requestArgs={name,args};};
 $('optimizeRoute').onclick();
 assert.equal(requestArgs.name,'optimize');
 assert.equal(requestArgs.args.edit.points[0].id,'draft');
 state.optimization_candidate.source_edit=structuredClone(requestArgs.args.edit);
 renderV24Controls();assert.equal($('acceptOptimization').disabled,false);
 pending.points[0].point[1]=11;
 renderV24Controls();assert.equal($('acceptOptimization').disabled,true);
 assert.equal($('optimizeRoute').disabled,false);
 pending=null;editUndo=[];
 picked={index:0,point:[250,0,0],station:250,hoseRole:'start'};commitDrag([0,2,0]);
 const hoseStart=pending.points[0].id;
 commitDrag([0,0,2]);
 picked={index:0,point:[290,0,0],station:290,hoseRole:'body'};commitDrag([0,6,0]);
 assert.equal(pending.kind,'hose');
 assert.equal(pending.points.length,2);
 assert.equal(pending.points[0].id,hoseStart);
 assert.equal(pending.points[0].hose_role,'start');
 assert.deepEqual(Array.from(pending.points[0].point),[250,2,2]);
 assert.equal(pending.points[1].hose_role,'body');
 $('optimizeRoute').onclick();
 assert.equal(requestArgs.args.edit.kind,'hose');
 assert.equal(requestArgs.args.scope,undefined,'whole-route fallback is explicitly selected');
 $('undoEdit').onclick();assert.equal(pending.points.length,1);
`,scope);
