"use strict";
const $ = id => document.getElementById(id);
const canvas=$("scene"), ctx=canvas.getContext("2d");
let state={revision:0,routes:[],pipes:[],environment_parts:[]}, selected=0, inspected=0, selectedPart=null, picked=null, preview=null, gesture=null;
let cameraBasis=presetBasis("iso"),center=[0,0,0],scale=1,pan=[0,0],width=1,height=1,frame=0;
let editMode=true, busy=false, activeAction=null, mode="route", pending=null, sourceChoices=[],modelView=null,productTreeNodes=[],productSelection=new Set(),productParents=new Map(),productNodeMap=new Map();
let modelReady=false, modelFit=false, previewComponents=null;
const loadedModels=new Map();
// Drafts belong to stable part IDs, so polling and selecting another part keep edits.
const partDrafts=new Map();
let modelRequest=null;
let taskDisplay=null,modelDrawError="";
const activityTitles={
  choose_model:"读取环境模型",choose_model_selection:"读取环境模型",add_part:"添加环境零件",update_part:"更新环境零件",
  reference_sources:"读取点来源",reference_import:"测量参考点线",catia_sources:"读取命名点组来源",import_catia:"测量命名管路点",
  plan:"规划管路",optimize:"整管重新规划",accept_optimization:"保存重规划结果",open_project:"读取工程",resume_result:"恢复工程"
};
function startActivity(action,args,started,message){
  const confirming=action==="accept_optimization"&&taskDisplay?.waitingForAcceptance;
  const title=confirming?taskDisplay.title:action==="optimize"&&args?.scope==="hose_local"?"胶管局部重算":activityTitles[action];
  if(action==="discard_optimization"&&taskDisplay?.waitingForAcceptance){
    activityStage("正在放弃候选",taskDisplay.percent);return;
  }
  const continuation=confirming||action==="choose_model_selection"&&taskDisplay?.waitingForSelection;
  taskDisplay=title?{title,started:continuation?taskDisplay.started:started,percent:continuation?taskDisplay.percent:0,
    message,outcome:"running"}:null;
  renderActivity();
}
function activityStage(message,percent){
  if(taskDisplay?.outcome!=="running")return;
  taskDisplay.message=message;taskDisplay.percent=Math.max(taskDisplay.percent,Math.min(99,Math.floor(percent||0)));
  renderActivity();
}
function receiveActivity(jobInfo){
  if(!jobInfo?.progress||jobInfo.status!=="running")return;
  const {message,completed,total}=jobInfo.progress;
  const count=Number.isInteger(total)?` · ${completed} / ${total} ${jobInfo.progress_unit||""}`:"";
  const percent=jobInfo.action==="accept_optimization"&&taskDisplay?.percent>=95?95+jobInfo.percent*.04:jobInfo.percent;
  activityStage(message+count,percent);
}
function finishActivity(message,outcome="done"){
  if(!taskDisplay)return;
  Object.assign(taskDisplay,{message,outcome,ended:Date.now()/1000});
  if(outcome==="done")taskDisplay.percent=100;
  renderActivity();
}
function renderActivity(){
  $("taskProgress").hidden=!taskDisplay;
  if(!taskDisplay)return;
  const {title,started,ended,percent,message,outcome}=taskDisplay;
  const seconds=Math.max(0,Math.floor((ended??Date.now()/1000)-started));
  $("taskTitle").textContent=title;
  if($("taskStage").textContent!==message)$("taskStage").textContent=message;
  $("taskElapsed").textContent=seconds<60?`${seconds} 秒`:`${Math.floor(seconds/60)} 分 ${seconds%60} 秒`;
  $("taskPercent").textContent=`阶段进度 ${percent}%`;
  $("taskBar").value=percent;$("taskProgress").dataset.outcome=outcome;
}
let serverSpecs={}, serverParameters={}, currentJob=null;
const warningDisclosure=new Map();
function hasUnsavedInput(){return !!pending||endpointDirty||specsChanged()||partDrafts.size>0;}
function guardUnload(event){if(hasUnsavedInput()){event.preventDefault();event.returnValue="";}}
function resetPanelScroll(){$("sidebar").scrollTop=0;}
function adoptState(next,replaceDraft=false){endpointAdopt(next,replaceDraft);state=next;endpointDisplayPipes();serverSpecs=Object.fromEntries(state.pipes.map(p=>[p.pipe_id,p.spec]));serverParameters=Object.fromEntries(state.pipes.map(p=>[p.pipe_id,JSON.stringify(p.engineering_parameters||{})]));state.pipes.forEach(p=>p.edits={...(p.engineering_parameters||{})});}
function specsChanged(){return state.pipes.some(p=>serverSpecs[p.pipe_id]!==p.spec||serverParameters[p.pipe_id]!==JSON.stringify(p.edits||{}));}
function updateProgress(jobInfo=currentJob){
  currentJob=jobInfo;
  if(busy&&activeAction==="optimize"){
    const message=jobInfo?.status==="done"?jobInfo.result?.message||"新路线已完成整管校核":
      jobInfo?.status==="error"?`${jobInfo.scope==="hose_local"?"局部重算":"全线重新规划"}未完成：${jobInfo.message||"请查看状态提示"}`:
      jobInfo?.progress?.message||"正在重新规划整根管路…";
    $("optimizationProgress").textContent=message;return;
  }
  if(!busy||activeAction!=="plan")return;
  const seconds=Math.max(0,Math.floor(Date.now()/1000-(jobInfo?.started_at||Date.now()/1000)));
  $("elapsed").textContent=seconds<60?`已运行 ${seconds} 秒`:`已运行 ${Math.floor(seconds/60)} 分 ${seconds%60} 秒`;
  const progress=jobInfo?.progress;
  const message=progress?.message||"正在准备规划…";
  if($("planningProgress").textContent!==message)$("planningProgress").textContent=message;
}
function optimizationTerminalMessage(result,errorMessage=""){
  return errorMessage?`优化操作未完成：${errorMessage}`:result?.result?.message||"重新规划操作已完成";
}
setInterval(()=>{updateProgress();renderActivity();},1000);
try {modelView=new ModelViewport($("modelScene"));}
catch(error){setStatus(error.message,"error");}

function setStatus(message,kind="") {
  $("status").textContent=message;$("indicator").className=kind;
  $("operationError").hidden=kind!=="error";
  $("operationError").textContent=kind==="error"?message:"";
}
function element(tag,text,className) {const node=document.createElement(tag);if(text!==undefined)node.textContent=text;if(className)node.className=className;return node;}
function selectedPointPosition(){return picked ? add(draftPoint(picked),gesture?.kind==="edit"?gesture.delta:[0,0,0]):[0,0,0];}
function fmt(value,unit=""){return value===null||value===undefined?"未提供":typeof value==="number"?`${Number(value.toFixed(2))}${unit==="°"?"°":""}`:String(value);}

async function request(path,body) {
  const response=await fetch(path,body?{method:"POST",headers:{"Content-Type":"application/json","X-Workbench-Token":state.token},body:JSON.stringify({...body,revision:state.revision})}:{});
  const result=await response.json();if(!response.ok)throw Error(result.error||"请求失败");return result;
}
async function job(action,args={},message="正在处理…") {
  if(busy)return;
  const previousDraftKey=draftKey();
  if(action==="optimize")state.optimization_candidate=null;
  const replacesEnvironment=["choose_model","choose_model_selection","open_project","resume_result"].includes(action);
  if(partDrafts.size&&replacesEnvironment&&!window.confirm("有环境零件约束尚未保存。继续会放弃这些修改，是否继续？"))return;
  if(action==="plan"&&partDrafts.size){setStatus("请先保存或撤销环境零件约束，再生成规划。","error");return;}
  if((specsChanged()||endpointDirty)&&["resume_result","open_project","import_catia"].includes(action)&&
      !window.confirm("配置尚未保存。继续会放弃这些修改，是否继续？"))return;
  endpointCapture();
  busy=true;activeAction=action;currentJob={started_at:Date.now()/1000};
  startActivity(action,args,currentJob.started_at,message);renderControls();setStatus(message,"busy");
  if(action==="plan")resetPanelScroll();
  let result=null,errorMessage="";
  try{
    await request("/api/"+action,args);
    while(true){await new Promise(resolve=>setTimeout(resolve,350));result=await request("/api/job");
      receiveActivity(result);updateProgress(result);if(result.status!=="running")break;}
    if(result.status==="error"&&result.progress)activityStage(result.progress.message,result.percent);
    if(result.status==="error")throw Error(result.message);
    const oldStage=state.stage,selections=Object.fromEntries(state.pipes.map(p=>[p.pipe_id,p.spec])),parameterEdits=Object.fromEntries(state.pipes.map(p=>[p.pipe_id,{...(p.edits||{})}]));
    if(action==="update_part_rule"){
      const part=state.environment_parts.find(item=>item.name===args.name);
      if(part)partDrafts.delete(String(part.id));
    }
    if(replacesEnvironment&&(Object.prototype.hasOwnProperty.call(result.result||{},"reset_models")||action==="resume_result")){partDrafts.clear();selectedPart=null;}
    adoptState(await request("/api/state"),["open_project","convert_v3","plan","save_draft","update_draft","reference_import","import_catia","resume_result"].includes(action));
    if(["add_part","update_part"].includes(action)&&state.selected_part){selectedPart=String(state.environment_parts.find(part=>part.name===state.selected_part||part.id===state.selected_part)?.id||selectedPart||"");}
    if(["open_project","plan"].includes(action))warningDisclosure.clear();
    if(!["plan","open_project","save_draft","update_draft","reference_import","import_catia","resume_result"].includes(action)&&state.stage==="configure")
      for(const pipe of state.pipes)if(selections[pipe.pipe_id]){pipe.spec=selections[pipe.pipe_id];pipe.parameters=pipe.spec_parameters[pipe.spec];pipe.edits=parameterEdits[pipe.pipe_id]||{};}
    selected=Math.max(0,Math.min(selected,state.routes.length-1));inspected=Math.min(inspected,Math.max(0,state.pipes.length-1));
    if(["edit","accept_optimization","open_project","convert_v3","plan","configure","resume_result"].includes(action)){if(["edit","accept_optimization"].includes(action)&&previousDraftKey)localStorage.removeItem(previousDraftKey);editUndo=[];pending=null;preview=null;picked=null;previewComponents=null;$("pickInfo").hidden=true;}
    // Keep unchanged GPU meshes and the camera while the changed part is loading.
    if(result.result?.reset_models){modelReady=false;if(replacesEnvironment)modelFit=false;}
    renderAll();
    if(action==="optimize"&&state.optimization_candidate){$("showCandidate").checked=true;schedule();}
    if(["open_project","resume_result","plan"].includes(action))offerDraftRecovery();
    if(action==="prices")renderCostTables();
    if(result.result?.display_dir)await waitForDisplay(result.result.display_dir);
    else await refreshModels();
    if(oldStage!==state.stage){fitView();resetPanelScroll();}
    setStatus(result.result?.message||"操作完成");
    completeVisibleAction(action,result.result);
    return result.result;
  }catch(error){errorMessage=error.message;finishActivity(errorMessage,result?.cancelled?"cancelled":"error");setStatus(errorMessage,result?.cancelled?"":"error");}
  finally{
    busy=false;activeAction=null;renderControls();renderParameters();schedule();
    if(["optimize","accept_optimization","discard_optimization"].includes(action))
      $("optimizationProgress").textContent=optimizationTerminalMessage(result,errorMessage);
  }
}
function completeVisibleAction(action,result){
  if(!taskDisplay)return;
  if(result?.cancelled){finishActivity(result.message,"cancelled");return;}
  if(action==="discard_optimization"){finishActivity(result?.message||"已放弃候选","cancelled");return;}
  if(action==="optimize"){
    activityStage("候选已通过整管校核，接受候选后保存",95);
    taskDisplay.waitingForAcceptance=true;taskDisplay.outcome="waiting";renderActivity();return;
  }
  if(result?.selection_required){
    activityStage("请选择要导入的装配或部件",18);taskDisplay.waitingForSelection=true;
    taskDisplay.outcome="waiting";renderActivity();return;
  }
  if(["reference_sources","catia_sources"].includes(action)){
    activityStage("正在显示可选来源",96);return;
  }
  const labels={reference_import:"测量完成，候选点线已可选择",import_catia:"测量完成，管路点已可选择",
    plan:"整管及管间校核通过，工程路线与清单已保存"};
  const message=labels[action]||(result?.display_dir&&modelReady?"环境网格已显示":result?.message)||"操作完成";
  // Wait until job cleanup has enabled the selection controls and the view has drawn.
  const displayed=taskDisplay;
  requestAnimationFrame(()=>{if(taskDisplay===displayed)finishActivity(message);});
}
function renderControls(){
  const editing=state.stage==="edit",planning=busy&&activeAction==="plan",legacy=!!state.legacy_readonly;
  $("sidebar").classList.toggle("editing-workspace",editing);
  window.removeEventListener("beforeunload",guardUnload);
  if(hasUnsavedInput())window.addEventListener("beforeunload",guardUnload);
  $("routeMode").setAttribute("aria-pressed",String(mode==="route"));
  $("hoseMode").setAttribute("aria-pressed",String(mode==="hose"));
  $("hoseXyzMode").setAttribute("aria-pressed",String(mode==="hoseXyz"));
  $("inputPanel").hidden=editing||planning;
  $("projectState").textContent=planning?"规划中":editing?"已有结果":state.environment_dirty?"环境待规划":specsChanged()?"规格待规划":modelReady&&state.pipes.length?"输入就绪":"待完善输入";
  $("pointSource").textContent=state.point_source||"未记录来源";
  $("pointSource").title=$("pointSource").textContent;
  const domain=state.planning_domain,domainLabel=$("planningDomain");
  if(domainLabel){domainLabel.hidden=!domain;domainLabel.textContent=domain?`案例搜索范围：(${domain.bounds_mm[0].join(", ")}) ～ (${domain.bounds_mm[1].join(", ")}) mm · 无地面`:"";}
  $("resultState").hidden=!state.has_result;
  $("resultState").textContent=editing?(legacy?"旧规则工程 · 只读查看 · 尚未完成 v3 复核":"正在查看已完成结果 · 已保存"):specsChanged()?"规格已修改，尚未重新规划。第 3 步仍为上次结果。":"已保留上次结果，可点击第 3 步返回。";
  $("resultState").classList.toggle("changed",specsChanged());
  updateProgress();$("editPanel").hidden=!editing||legacy;
  $("planningPanel").hidden=!planning;
  $("configureStep").disabled=busy||!!pending;
  $("configureStep").title=editing?"查看模型与规格，保留已完成路线":"查看模型与规格";
  $("configureStep").classList.toggle("return-step",editing);
  $("resultStep").disabled=busy||!!pending||!state.has_result;
  $("resultStep").title=state.has_result?"返回上次规划结果及其对应模型与规格，无需重新规划":"完成规划后可进入";
  $("resultStep").classList.toggle("return-step",!editing&&!!state.has_result);
  $("plan").hidden=editing;$("exportCatia").hidden=!editing||legacy;
  $("convertV3").hidden=!editing||!legacy;$("convertV3").disabled=busy||!!pending||state.environment_dirty;
  $("plan").textContent=planning?"正在规划…":state.has_result?"重新生成规划":"生成规划";
  $("plan").disabled=busy||!modelReady||!state.pipes.length||partDrafts.size>0;
  $("exportCatia").disabled=busy||!!pending||state.environment_dirty||!state.routes.length||state.routes.some(r=>!r.exportable);
  for(const id of ["chooseModel","readCatia","openProject","routeMode","hoseMode","hoseXyzMode","hangerDemo"])
    $(id).disabled=busy||!!pending;
  renderPartControls();
  const target=state.routes[selected]?.pipe_id;
  $("editTarget").textContent=target?`编辑对象：${target}`:"请点击选择编辑管路";
  $("applyEdit").textContent=pending?.kind==="hose"?"应用 · 局部重新规划":target?`应用到 ${target}`:"应用微调";
  $("pendingInfo").textContent=pending?.kind==="hose"?"胶管编辑已暂存。应用后可比较原路线和局部候选；需要整管搜索时可选全线重新规划。":"途径点已暂存。发起全线重新规划后，可以比较原路线与候选。";
  $("exportState").hidden=!editing;
  $("exportState").textContent=legacy?"当前几何按旧规则保存。转换会单独保存 v3 工程，并按新的胶管、壁厚和环境约束重新校核。":pending?"编辑草稿尚未应用，请先接受候选或取消":state.routes.some(r=>!r.exportable)?"存在不可导出的几何，请查看检查结果":state.routes.some(r=>r.warnings.length)?"可导出 · 存在约束提醒 / 未判定项":"可导出 · 结果已保存";
  $("applyEdit").hidden=pending?.kind==="batch";$("applyEdit").disabled=busy||!pending||legacy||state.environment_dirty||pending.kind==="batch";$("discardEdit").disabled=busy||!pending;
  renderV24Controls();
  document.querySelectorAll(".pipe-card select").forEach(node=>node.disabled=busy);
  $("showFolder").hidden=!state.saved;$("showFolder").disabled=busy;
  $("pendingInfo").hidden=!pending;
  $("modelSelection").hidden=!currentPart()||!$("pickInfo").hidden;
  $("modeLabel").textContent=planning?"路径规划":editing?"画面微调":"规格设置";
  $("sceneTitle").textContent=planning?"正在规划路径":editing?"最终工程路线":"模型与端点";
  $("sceneSubtitle").textContent=planning?"完成后自动进入微调与导出":editing?(legacy?"旧规则只读查看 · 转换后可微调与导出":"悬停查看参数 · 拖动调整局部"):"设置每根管的规格，然后生成规划";
  $("inputHint").textContent=state.pipes.length?`已读取 ${state.pipes.length} 根管路。`:"选择环境与参考点文档，然后设置管路端点。";
  $("emptyHint").hidden=!!state.pipes.length;
  $("steps").querySelectorAll("li").forEach((li,i)=>{
    const active=i===(planning?1:editing?2:0);li.classList.toggle("active",active);
    if(active)li.setAttribute("aria-current","step");else li.removeAttribute("aria-current");
  });
  endpointControls();
}
function currentPart(){return (state.environment_parts||[]).find(part=>String(part.id)===selectedPart);}
function productRef(node){return String(node.ref||node.source_ref||node.id||"");}
function productChildren(node){return Array.isArray(node.children)?node.children:[];}
function indexProductTree(nodes,parentRef=""){
  for(const node of nodes){
    const ref=productRef(node);if(!ref)continue;
    productNodeMap.set(ref,node);if(parentRef)productParents.set(ref,parentRef);
    indexProductTree(productChildren(node),ref);
  }
}
function productDescendantRefs(node){
  const refs=[];for(const child of productChildren(node)){const ref=productRef(child);if(ref){refs.push(ref);refs.push(...productDescendantRefs(child));}}
  return refs;
}
function hasSelectedProductAncestor(ref){let parent=productParents.get(ref);while(parent){if(productSelection.has(parent))return true;parent=productParents.get(parent);}return false;}
function syncProductChecks(){
  document.querySelectorAll("#productTree input[data-product-ref]").forEach(input=>{
    const ref=input.dataset.productRef;input.checked=productSelection.has(ref);input.disabled=productNodeMap.get(ref)?.selectable===false||hasSelectedProductAncestor(ref);
  });
}
function setProductSelection(ref,checked){
  const node=productNodeMap.get(ref);if(!node||node.selectable===false)return;
  if(checked){
    if(hasSelectedProductAncestor(ref)){syncProductChecks();return;}
    for(const childRef of productDescendantRefs(node))productSelection.delete(childRef);
    productSelection.add(ref);
  }else productSelection.delete(ref);
  syncProductChecks();
}
function productTreeRow(node,depth){
  const ref=productRef(node),children=productChildren(node),wrapper=element("div",undefined,"product-tree-node");
  wrapper.dataset.productRef=ref;wrapper.dataset.depth=String(depth);
  const row=element("div",undefined,"product-tree-row");row.setAttribute("role","treeitem");row.setAttribute("aria-level",String(depth+1));
  const toggle=element("button",children.length?"▾":"","product-tree-toggle");toggle.type="button";toggle.setAttribute("aria-label",children.length?"折叠子装配件":"无子装配件");toggle.disabled=!children.length;
  const childBox=element("div",undefined,"product-tree-children");
  if(children.length){toggle.onclick=()=>{const collapsed=childBox.hidden=!childBox.hidden;toggle.textContent=collapsed?"▸":"▾";toggle.setAttribute("aria-expanded",String(!collapsed));};toggle.setAttribute("aria-expanded","true");}
  const check=element("input");check.type="checkbox";check.dataset.productRef=ref;check.setAttribute("aria-label",`选择 ${node.label||ref}`);check.disabled=node.selectable===false;
  check.onchange=()=>setProductSelection(ref,check.checked);
  const label=element("label",undefined,"product-tree-label");label.append(element("span",node.label||ref));
  label.onclick=event=>{if(event.target===label&&!check.disabled){check.checked=!check.checked;setProductSelection(ref,check.checked);}};
  const meta=[];if(node.kind)meta.push(node.kind==="Part"?"CATPart":node.kind);if(node.kind!=="Part"&&Number.isFinite(node.part_count))meta.push(`${node.part_count} 个 Part`);
  if(meta.length)label.append(element("small",meta.join(" · "),"product-tree-meta"));
  row.append(toggle,check,label);wrapper.append(row);
  for(const child of children)childBox.append(productTreeRow(child,depth+1));
  if(children.length)wrapper.append(childBox);return wrapper;
}
function openProductDialog(result){
  const nodes=Array.isArray(result?.product_tree)?result.product_tree:Array.isArray(result?.products)?result.products:[];
  if(!nodes.length){setStatus("CATIA 没有返回可选择的装配或部件","error");return;}
  productTreeNodes=nodes;productSelection=new Set();productParents=new Map();productNodeMap=new Map();indexProductTree(nodes);
  $("productTree").replaceChildren(...nodes.map(node=>productTreeRow(node,0)));$("productDialogTitle").textContent="选择环境装配件";
  $("productDialogHint").textContent=result.message||"可整选 Product，或选择子 Product / CATPart；选中父节点后子项不重复导出。";
  $("productDialog").showModal();
}
function partMode(part){return part.role==="ignore"?"ignore":part.role==="obstacle"&&part.boundary==="hard"?"hard":"readonly";}
function partValues(part){return {mode:partMode(part),clearance:String(part.clearance??0),solid:!!part.solid};}
function selectPart(id){selectedPart=id?String(id):null;renderPartPanel();renderControls();schedule();}
function capturePartDraft(){
  const part=currentPart();if(!part||state.stage!=="configure"||partMode(part)==="readonly")return;
  const draft={mode:$("partRuleMode").value,clearance:$("partRuleClearance").value,solid:$("partRuleSolid").checked};
  const saved=partValues(part);
  if(draft.mode===saved.mode&&draft.clearance!==""&&Number(draft.clearance)===Number(saved.clearance)&&draft.solid===saved.solid)partDrafts.delete(selectedPart);
  else partDrafts.set(selectedPart,draft);
  renderPartControls();renderControls();
}
function renderPartControls(){
  const part=currentPart(),draft=partDrafts.get(selectedPart),editing=state.stage==="edit";
  const mode=draft?.mode|| (part?partMode(part):"readonly");
  const locked=busy||!!pending||editing||!part||part.status!=="ready"||partMode(part)==="readonly";
  $("partSelect").disabled=busy||!!pending||!(state.environment_parts||[]).length;
  $("partActions").hidden=editing;
  $("addPart").disabled=busy||!!pending;
  $("updatePart").disabled=busy||!!pending||!part||!["ready","error"].includes(part.status);
  $("partRuleMode").disabled=locked;
  $("partRuleClearance").disabled=locked||mode!=="hard";
  $("partRuleSolid").disabled=locked||mode!=="hard";
  $("partRuleActions").hidden=editing||!part||partMode(part)==="readonly";
  $("applyPartRule").disabled=locked||!draft;
  $("discardPartRule").disabled=locked||!draft;
  $("partState").textContent=!part?"未选择":draft?"未保存":editing?"结果约束":state.environment_dirty?"待规划":"已保存";
  $("partState").classList.toggle("changed",!!draft||!!state.environment_dirty);
  $("partRuleNotice").textContent=editing?"当前显示这次规划使用的约束。返回“模型与规格”后可修改。":!part?"":partMode(part)==="readonly"?"此零件使用既有的地面或其他特殊规则，当前只读。":draft?"修改尚未保存；切换零件会保留草稿。":mode==="ignore"?"此零件只用于显示，不参与管路避让。":"";
  $("partDraftSummary").hidden=!partDrafts.size;
  $("partDraftSummary").textContent=`有 ${partDrafts.size} 个零件的约束未保存，请逐个保存或撤销后再规划。`;
}
function renderPartPanel(){
  const parts=state.environment_parts||[],select=$("partSelect");
  $("partCount").textContent=parts.length;
  if(!parts.some(part=>String(part.id)===selectedPart)){
    const restored=parts.find(part=>part.name===state.selected_part||String(part.id)===String(state.selected_part));
    selectedPart=String(restored?.id??parts[0]?.id??"")||null;
  }
  const options=parts.map(part=>[String(part.id),part.label||part.name]);
  if(select.dataset.options!==JSON.stringify(options)){
    select.replaceChildren();
    if(!parts.length){const option=element("option","尚未读取环境零件");option.value="";select.append(option);}
    for(const [id,label] of options){const option=element("option",label);option.value=id;select.append(option);}
    select.dataset.options=JSON.stringify(options);
  }
  select.value=selectedPart||"";
  const part=currentPart();$("partRuleEditor").hidden=!part;
  const statusNames={pending:"等待读取",loading:"正在读取",ready:"已加载",error:"读取失败"};
  $("partHint").textContent=part?`${statusNames[part.status]||"等待读取"} · 选中零件在右侧以青绿色高亮${part.error?`；${part.error}`:""}`:"添加环境零件后，可分别设置净空与避让方式。";
  if(part){
    const values=partDrafts.get(selectedPart)||partValues(part);
    const readonlyOption=$("partRuleMode").querySelector('[value="readonly"]');
    if(values.mode==="readonly"&&!readonlyOption){const option=element("option",part.role==="ground"?"地面基准（只读）":"既有特殊约束（只读）");option.value="readonly";$("partRuleMode").append(option);}
    if(values.mode!=="readonly"&&readonlyOption)readonlyOption.remove();
    $("partRuleMode").value=values.mode;
    if($("partRuleClearance").value!==values.clearance)$("partRuleClearance").value=values.clearance;
    $("partRuleSolid").checked=values.solid;
  }
  for(const model of modelView?.models.values()||[]){const current=parts.find(item=>String(item.id)===String(model.id));model.selected=String(model.id)===selectedPart;if(current)model.role=current.role;}
  $("modelSelection").hidden=!part;
  $("modelSelection").textContent=part?`已选零件：${part.label||part.name}`:"";
  renderPartControls();schedule();
}
function renderList(){
  if(state.stage==="configure"&&endpointDraft){renderEndpointPipes();return;}
  $("pipeList").replaceChildren();$("pipeCount").textContent=state.pipes.length;
  state.pipes.forEach((pipe,index)=>{
    const card=element("div",undefined,"pipe-card"+(index===inspected?" active":""));card.dataset.pipeId=pipe.pipe_id;
    card.classList.toggle("final",state.stage==="edit");
    const row=element("div",undefined,"row"),name=element("button",pipe.pipe_id,"pipe-select");name.type="button";name.setAttribute("aria-label",`选择 ${pipe.pipe_id}`);row.append(name);
    const route=state.routes.find(r=>r.pipe_id===pipe.pipe_id);
    name.title=pipe.pipe_id+" · "+(state.specs.find(s=>s.id===pipe.spec)?.label||pipe.spec)+(route?` · ${route.warnings.length} 条检查提醒`:"");
    row.append(element("span",route?`${route.warnings.length} 条警告`:`${pipe.clamp_segments.length} 只卡扣`,"muted"));card.append(row);
    if(state.stage!=="edit"){
      const select=element("select");select.setAttribute("aria-label",pipe.pipe_id+" 管径与材料");
      state.specs.forEach(spec=>{const option=element("option",spec.label);option.value=spec.id;select.append(option);});select.value=pipe.spec;
      select.addEventListener("change",()=>{pipe.spec=select.value;pipe.parameters=pipe.spec_parameters[select.value];inspect(index);renderControls();});
      select.addEventListener("click",event=>event.stopPropagation());card.append(select);
    }else card.append(element("div",state.specs.find(s=>s.id===pipe.spec)?.label||pipe.spec,"sub"));
    card.addEventListener("click",()=>{inspect(index);if(!pending){selected=state.routes.findIndex(r=>r.pipe_id===pipe.pipe_id);picked=null;renderControls();inspect(index);schedule();}});
    $("pipeList").append(card);
  });
}
function inspect(index){
  if(index<0||index>=state.pipes.length)return;
  if(directionTarget&&directionTarget.pipe_id!==state.pipes[index].pipe_id){
    closeDirectionEditor();renderCandidates();renderControls();
  }
  inspected=index;
  document.querySelectorAll(".pipe-card").forEach((card,i)=>{
    card.classList.toggle("active",i===index);
    card.classList.toggle("editing",state.stage==="edit"&&state.pipes[i].pipe_id===state.routes[selected]?.pipe_id);
    card.querySelector(".pipe-select").setAttribute("aria-pressed",String(state.stage==="edit"&&state.pipes[i].pipe_id===state.routes[selected]?.pipe_id));
  });
  renderParameters();
  schedule();
}
function renderParameters(){
  const pipe=state.pipes[inspected];
  $("parameters").replaceChildren();$("keyParameters").replaceChildren();$("warnings").replaceChildren();
  if(!pipe){$("parameterTitle").textContent="管路参数";$("parameterHint").textContent="";return;}
  if(!warningDisclosure.has(pipe.pipe_id))warningDisclosure.set(pipe.pipe_id,new Map());
  const disclosure=warningDisclosure.get(pipe.pipe_id);
  const route=state.routes.find(r=>r.pipe_id===pipe.pipe_id);
  $("parameterTitle").textContent="正在查看："+pipe.pipe_id;
  $("parameterHint").textContent=route?(pending?"拖动预览尚未应用，下列为已应用的参数。":"显示当前路线实际值与工艺要求；返回规格设置可修改参数。"):"当前显示选定规格；下方带输入框的参数可直接修改，生成规划时生效。";
  const rows=route?.parameters||pipe.parameters;
  const edits=pipe.edits||{};
  for(const item of rows)for(const target of ["actual","recommended","minimum"]){const key=item[`${target}_key`];if(key&&Object.prototype.hasOwnProperty.call(edits,key))item[target]=edits[key];}
  const keys=route?["金属外径","总长度","金属最小弯曲半径","胶管长度","胶管安装余量 L − d","每端铝套长度"]:["金属牌号","金属外径","金属壁厚","胶管型号","胶管外径","固定卡扣"];
  for(const key of keys){const item=rows.find(row=>row.label===key);if(!item)continue;
    const entry=element("div",undefined,item.status);entry.append(element("dt",key),element("dd",fmt(item.actual,item.unit)));
    $("keyParameters").append(entry);
  }
  const appendValue=(tr,item,target)=>{
    const td=element("td");const key=item[`${target}_key`];
    if(target==="actual" && item.input_type==="checkbox"){
      if(state.stage==="edit")td.textContent=item.actual?"已启用":"已关闭";
      else{
        const input=element("input");input.type="checkbox";input.checked=item.actual;input.disabled=busy;
        input.setAttribute("aria-label",item.label);
        input.onchange=()=>{edits[key]=input.checked;pipe.edits=edits;renderParameters();renderControls();};
        td.append(input);
      }
    }
    else if(!key||state.stage==="edit")td.textContent=item[target]==null?(target==="actual"?"未提供":"—"):fmt(item[target],item.unit);
    else{
      const input=document.createElement("input");input.className="parameter-input";input.type=item.input_type||"number";input.value=item[target]==null?"":String(item[target]);input.setAttribute("aria-label",`${item.label} ${target==="actual"?"实际/选定":target==="recommended"?"推荐":"极限"}`);input.title=item.source;input.disabled=busy;
      if(input.type==="number"){input.step=item.unit==="°"?"0.1":"0.01";input.min=String(item.input_min??0);if(item.input_max!=null)input.max=String(item.input_max);}
      input.addEventListener("change",()=>{const raw=input.value.trim(),next=input.type==="number"?(raw===""?null:Number(raw)):raw; if(input.type==="number"&&raw!==""&&!Number.isFinite(next))return; edits[key]=next;item[target]=next;pipe.edits=edits;renderParameters();renderControls();});
      td.append(input);
    }
    tr.append(td);
  };
  for(const item of rows){
    const tr=element("tr",undefined,item.status);const label=element("td",item.label);label.title=item.source;tr.append(label);
    appendValue(tr,item,"actual");appendValue(tr,item,"recommended");appendValue(tr,item,"minimum");
    $("parameters").append(tr);
  }
  $("warningsPanel").hidden=!route;
  if(route){
    $("warningCount").textContent=route.warnings.length;
    // Group messages without dropping any detail or pretending repeated checks are distinct locations.
    const groups=new Map();
    for(const warning of route.warnings){
      const unknown=/未提供|缺少|未校核|未重新校核|无法判定/.test(warning);
      const category=unknown?"未判定":"约束提醒",name=warning.split("：")[0],key=category+name;
      if(!groups.has(key))groups.set(key,{category,name,items:[]});groups.get(key).items.push(warning);
    }
    for(const category of ["约束提醒","未判定"]){
      const matching=[...groups.values()].filter(g=>g.category===category);if(!matching.length)continue;
      $("warnings").append(element("h3",category));
      for(const group of matching){const details=element("details"),summary=element("summary",`${group.name}${group.items.length>1?` · ${group.items.length} 项`:""}`),list=element("ul");
        const key=group.category+group.name;
        details.open=disclosure.get(key)||false;
        details.addEventListener("toggle",()=>disclosure.set(key,details.open));
        group.items.forEach(item=>list.append(element("li",item)));details.append(summary,list);$("warnings").append(details);
      }
    }
    if(!route.warnings.length)$("warnings").append(element("p","已执行的检查未发现违规；缺少数据的条目仍未判定。","hint"));
  }
}
function renderAll(){
  renderList();inspect(inspected);renderParameters();renderCandidates();renderPartPanel();renderControls();
  $("saddles").replaceChildren();for(const row of state.saddles||[]){const tr=element("tr");row.forEach(value=>tr.append(element("td",String(value))));$("saddles").append(tr);}
  schedule();
}
function fitView(){
  const points=[...state.pipes.flatMap(p=>[p.start,p.goal]).filter(Boolean),...endpointFitPoints()];
  for(const model of modelView?.models.values()||[]){const [a,b]=model.bounds;for(let i=0;i<8;i++)points.push([0,1,2].map(k=>(i&(1<<k))?b[k]:a[k]));}
  if(!points.length)return;
  const lo=[0,1,2].map(k=>Math.min(...points.map(p=>p[k]))),hi=[0,1,2].map(k=>Math.max(...points.map(p=>p[k])));
  center=mul(add(lo,hi),.5);pan=[0,0];
  const b=basis();let minX=Infinity,maxX=-Infinity,minY=Infinity,maxY=-Infinity;
  function include(x,y,z){const dx=x-center[0],dy=y-center[1],dz=z-center[2],px=dx*b.right[0]+dy*b.right[1]+dz*b.right[2],py=dx*b.up[0]+dy*b.up[1]+dz*b.up[2];minX=Math.min(minX,px);maxX=Math.max(maxX,px);minY=Math.min(minY,py);maxY=Math.max(maxY,py);}
  for(const pipe of state.pipes){if(pipe.start)include(...pipe.start);if(pipe.goal)include(...pipe.goal);}
  for(const point of endpointFitPoints())include(...point);
  for(const route of state.routes)for(const point of route.path)include(...point);
  for(const model of modelView?.models.values()||[])for(let i=0;i<model.vertices.length;i+=6)include(model.vertices[i],model.vertices[i+1],model.vertices[i+2]);
  scale=Math.min((width-80)/Math.max(10,maxX-minX),(height-160)/Math.max(10,maxY-minY));
  pan=[-(minX+maxX)*.5*scale,(minY+maxY)*.5*scale];
  schedule();
}
function resize(){const rect=$("viewer").getBoundingClientRect();width=rect.width;height=rect.height;const dpr=Math.min(devicePixelRatio||1,2);canvas.width=Math.round(width*dpr);canvas.height=Math.round(height*dpr);ctx.setTransform(dpr,0,0,dpr,0,0);schedule();}
new ResizeObserver(resize).observe($("viewer"));
function bindSidebarDivider(){
  const divider=$("sidebarDivider"),sidebar=$("sidebar"),layout=divider.parentElement;
  let pointer=null,offset=0;
  function limits(){
    const width=layout.clientWidth;
    return {min:Math.min(230,width*.46),max:width*.68};
  }
  function sync(){
    const {min,max}=limits(),width=Math.round(sidebar.getBoundingClientRect().width);
    divider.setAttribute("aria-valuemin",Math.round(min));
    divider.setAttribute("aria-valuemax",Math.round(max));
    divider.setAttribute("aria-valuenow",width);
    divider.setAttribute("aria-valuetext",width+" 像素");
  }
  function setWidth(width){
    const {min,max}=limits();
    layout.style.setProperty("--sidebar-width",Math.min(max,Math.max(min,width))+"px");
  }
  divider.addEventListener("pointerdown",event=>{
    if(event.button!==0||pointer!==null)return;
    pointer=event.pointerId;offset=event.clientX-sidebar.getBoundingClientRect().width;
    divider.setPointerCapture(pointer);divider.focus();event.preventDefault();
  });
  divider.addEventListener("pointermove",event=>{
    if(event.pointerId===pointer)setWidth(event.clientX-offset);
  });
  divider.addEventListener("lostpointercapture",()=>{pointer=null;});
  divider.addEventListener("keydown",event=>{
    const {min,max}=limits(),width=sidebar.getBoundingClientRect().width;
    const choices={ArrowLeft:width-16,ArrowRight:width+16,Home:min,End:max};
    if(Object.hasOwn(choices,event.key)){event.preventDefault();setWidth(choices[event.key]);}
  });
  new ResizeObserver(sync).observe(sidebar);
}
bindSidebarDivider();
function pointMark(point,color,size,label){const p=project(point);ctx.beginPath();ctx.arc(p[0],p[1],size,0,Math.PI*2);ctx.fillStyle=color;ctx.fill();ctx.strokeStyle="#ffffff";ctx.lineWidth=1.5;ctx.stroke();if(label){ctx.font="10px Microsoft YaHei";ctx.fillStyle=color;ctx.fillText(label,p[0]+8,p[1]-7);}}
function draw(){
  ctx.clearRect(0,0,width,height);
  if(modelView){
    const components=[];
    state.routes.forEach((route,i)=>components.push(...(candidateComponents(i)||(i===selected&&previewComponents&&!state.optimization_candidate?previewComponents:route.components)).map(c=>({...c,highlighted:i===selected}))));
    try{modelView.draw({width,height,center,scale,pan,...basis()},components,-1,null,true);modelDrawError="";}
    catch(error){modelDrawError=error.message;setStatus(error.message,"error");}
  }
  state.pipes.forEach((pipe,index)=>{
    const prefix=state.stage==="edit"?"":pipe.pipe_id+" ",active=index===inspected;
    if(state.stage!=="configure"||!endpointDraft){if(pipe.start)pointMark(pipe.start,"#2c8876",active?5:3,active?prefix+"起点":null);if(pipe.goal)pointMark(pipe.goal,"#b46b4d",active?5:3,active?prefix+"终点":null);}
    for(const clamp of pipe.clamp_segments){
      if(clamp.entry&&clamp.exit){
        const a=project(clamp.entry), b=project(clamp.exit);
        ctx.beginPath();ctx.moveTo(a[0],a[1]);ctx.lineTo(b[0],b[1]);
        ctx.strokeStyle="#61849a";ctx.lineWidth=2;ctx.stroke();
      }
      if(clamp.entry)pointMark(clamp.entry,"#356488",3,active?clamp.name+" 前":null);
      if(clamp.exit)pointMark(clamp.exit,"#61849a",3,active?clamp.name+" 后":null);
    }
  });
  drawEndpointCandidates();
  drawWaypoints();
  if(state.stage==="edit"&&!state.legacy_readonly&&mode!=="hose"&&picked){pointMark(selectedPointPosition(),"#d29b36",6);drawMoveAxes();}
  if(state.stage==="edit"&&!state.legacy_readonly&&mode==="hose"&&state.routes[selected]){
    for(const handle of hoseHandles()){pointMark(handle.point,handle.kind==="move"?"#ad6553":"#d39e39",6,handle.kind==="move"?"整体滑动":handle.kind==="start"?"拉动起端":"拉动末端");}
  }
  if(state.stage==="edit"&&mode==="hoseXyz"&&state.routes[selected]){
    for(const handle of hoseHandles().filter(h=>h.kind!=="move"))pointMark(handle.point,"#d39e39",5,handle.kind==="start"?"胶管起端":"胶管末端");
  }
  const b=basis(),origin=[width-60,height-55];
  for(const axis of moveAxes){const x=origin[0]+dot(axis.vector,b.right)*30,y=origin[1]-dot(axis.vector,b.up)*30;ctx.beginPath();ctx.moveTo(...origin);ctx.lineTo(x,y);ctx.strokeStyle=axis.color;ctx.lineWidth=2;ctx.stroke();ctx.fillStyle=axis.color;ctx.font="11px sans-serif";ctx.fillText(axis.name,x+3,y);}
}
function pick(x,y,onlyIndex=null){
  let best=null;
  state.routes.forEach((route,index)=>{
    if(onlyIndex!==null&&onlyIndex!==index)return;
    const path=route.path;
    const st=route.stations?.length===route.path.length?route.stations:stations(route.path);
    for(let i=1;i<path.length;i++){
      const a=project(path[i-1]),b=project(path[i]),d=[b[0]-a[0],b[1]-a[1]],dd=dot(d,d);
      const t=dd?Math.max(0,Math.min(1,dot([x-a[0],y-a[1]],d)/dd)):0;
      const distance=Math.hypot(x-a[0]-t*d[0],y-a[1]-t*d[1]),depth=a[2]+t*(b[2]-a[2]);
      if(distance<Math.max(10,route.radius*scale+5)&&(!best||distance<best.distance-1||(Math.abs(distance-best.distance)<=1&&depth>best.depth))){
        const station=st[i-1]+t*(st[i]-st[i-1]);best={index,distance,depth,station,point:at(route.path,station,route.stations)};
      }
    }
  });return best;
}
function slicePath(path,start,end,st=stations(path)){return [at(path,start,st),...path.filter((p,i)=>st[i]>start&&st[i]<end),at(path,end,st)];}
function makePreviewComponents(route,path,hose){
  const st=route.stations?.length===path.length?route.stations:stations(path),total=st.at(-1),L=hose.hose_length_mm,S=hose.sleeve_length_mm,s=hose.position_s_mm;
  const cuts=[0,s-L/2-S,s-L/2,s+L/2,s+L/2+S,total],kinds=["aluminum","sleeve","hose","sleeve","aluminum"];
  return kinds.map((kind,i)=>{const source=route.components.find(c=>c.kind===kind);return {kind,color:source.color,radius:source.radius,path:slicePath(path,Math.max(0,cuts[i]),Math.min(total,cuts[i+1]),st)};}).filter((c,i)=>cuts[i+1]-cuts[i]>1e-7);
}
function displayedHose(){const route=state.routes[selected];if(!route)return null;const edit=gesture?.hose||pending;
  return edit?.kind==="hose"&&Number.isFinite(edit.center)?{...route.hose,position_s_mm:edit.center,hose_length_mm:edit.length}:route.hose;}
function hoseHandles(){const route=state.routes[selected],hose=displayedHose();if(!route||!hose)return[];const s=hose.position_s_mm,L=hose.hose_length_mm,st=route.stations?.length===route.path.length?route.stations:stations(route.path);
  return [{kind:"start",station:s-L/2},{kind:"move",station:s},{kind:"end",station:s+L/2}].map(h=>({...h,point:at(route.path,h.station,st)}));}
function pickHoseHandle(x,y){let best=null;for(const handle of hoseHandles()){const p=project(handle.point),distance=Math.hypot(x-p[0],y-p[1]);if(distance<11&&(!best||distance<best.distance))best={...handle,distance};}return best;}
function hosePointAtHit(hit,x,y){
  const route=state.routes[hit.index], hose=route.components.find(c=>c.kind==="hose");
  if(!hose)return null;
  for(const [role,station] of [["start",hose.start_s],["end",hose.end_s]]){
    const point=at(route.path,station),p=project(point);
    if(Math.hypot(x-p[0],y-p[1])<9)return identifyWaypoint({...hit,point,station,hoseRole:role});
  }
  return hit.station>hose.start_s&&hit.station<hose.end_s?identifyWaypoint({...hit,hoseRole:"body"}):null;
}
function position(event){const rect=canvas.getBoundingClientRect();return[event.clientX-rect.left,event.clientY-rect.top];}
canvas.addEventListener("contextmenu",event=>event.preventDefault());
canvas.addEventListener("pointerdown",event=>{
  if(busy||gesture||![0,1,2].includes(event.button))return;
  event.preventDefault();const [x,y]=position(event);let handle=null,axis=null;
  if(state.stage==="edit"&&!state.legacy_readonly&&event.button===0){if(mode==="hose")handle=pickHoseHandle(x,y);else axis=pickAxis(x,y);}
  canvas.setPointerCapture(event.pointerId);
  gesture={kind:handle?"hose":axis?"edit":event.button===1?"pan":event.button===0?"orbit":"context",axis:axis?.name,handle:handle?.kind,
    start:[x,y],last:[x,y],pan:[...pan],pointer:event.pointerId,moved:false,delta:[0,0,0],
    hoseBase:handle?{...displayedHose()}:null,hit:pick(x,y),candidate:event.button===0?pickEndpointCandidate(x,y):null};
});
canvas.addEventListener("pointermove",event=>{
  if(busy)return;const[x,y]=position(event);
  if(!gesture){const hit=pick(x,y);if(hit&&!directionTarget){const i=state.pipes.findIndex(p=>p.pipe_id===state.routes[hit.index].pipe_id);if(inspected!==i)inspect(i);}
    if(state.stage==="configure"&&!endpointDraft)state.pipes.forEach((pipe,i)=>{if([pipe.start,pipe.goal].filter(Boolean).some(point=>{const p=project(point);return Math.hypot(x-p[0],y-p[1])<8;}))inspect(i);});
    canvas.style.cursor=state.stage==="edit"&&!state.legacy_readonly&&(mode==="hose"?pickHoseHandle(x,y):pickAxis(x,y))?"grab":hit||pickEndpointCandidate(x,y)?"pointer":"default";return;}
  if(event.pointerId!==gesture.pointer)return;
  const dx=x-gesture.start[0],dy=y-gesture.start[1];gesture.moved||=Math.hypot(dx,dy)>3;if(!gesture.moved)return;
  if(gesture.kind==="orbit"){orbitBy(x-gesture.last[0],y-gesture.last[1]);gesture.last=[x,y];}
  else if(gesture.kind==="pan")pan=[gesture.pan[0]+dx,gesture.pan[1]+dy];
  else if(gesture.kind==="edit"){
    try{gesture.delta=dragDelta(dx,dy,gesture.axis);
      $("pickInfo").textContent=`${gesture.axis} 方向移动 ${norm(gesture.delta).toFixed(1)} mm · 途径点预览`;}
    catch(error){gesture.delta=[0,0,0];preview=null;previewComponents=null;setStatus(error.message,"error");}
  }else if(gesture.kind==="hose"){
    const route=state.routes[selected],hit=pick(x,y,selected);if(hit){
      const base=gesture.hoseBase,S=base.sleeve_length_mm,L=base.hose_length_mm,total=route.stations.at(-1);
      let start=base.position_s_mm-L/2,end=base.position_s_mm+L/2;
      if(gesture.handle==="move"){const s=Math.max(S+L/2,Math.min(total-S-L/2,hit.station));start=s-L/2;end=s+L/2;}
      else if(gesture.handle==="start")start=Math.max(S,Math.min(end-.1,hit.station));
      else end=Math.min(total-S,Math.max(start+.1,hit.station));
      gesture.hose={kind:"hose",center:(start+end)/2,length:end-start,handle:gesture.handle==="move"?"center":gesture.handle};
      previewComponents=makePreviewComponents(route,route.path,{...base,position_s_mm:(start+end)/2,hose_length_mm:end-start});
      $("pickInfo").hidden=false;$("pickInfo").textContent=`胶管长度 ${(end-start).toFixed(1)} mm · 中心距起点 ${((start+end)/2).toFixed(1)} mm · 预览`;
    }
  }schedule();
});
canvas.addEventListener("pointerup",event=>{
  if(!gesture||gesture.pointer!==event.pointerId)return;
  const [x,y]=position(event),last=gesture;gesture=null;canvas.releasePointerCapture(event.pointerId);
  if(!last.moved&&last.candidate&&state.stage==="configure"){endpointSelect(last.candidate.id,{scroll:true,source:"model"});return;}
  if(last.kind==="edit"&&last.moved&&norm(last.delta)>.05){commitDrag(last.delta);}
  else if(last.kind==="hose"&&last.moved&&last.hose){editUndo.push(pending?structuredClone(pending):null);pending={...pending,...last.hose};}
  else if(!last.moved&&state.stage==="edit"&&!state.legacy_readonly){
    if(last.hit&&(!pending||last.hit.index===selected)){selected=last.hit.index;picked=mode==="route"?identifyWaypoint(last.hit):mode==="hoseXyz"?hosePointAtHit(last.hit,x,y):null;inspect(state.pipes.findIndex(p=>p.pipe_id===state.routes[selected].pipe_id));
      $("pickInfo").hidden=false;$("pickInfo").textContent=mode==="hoseXyz"?(picked?"拖动 X / Y / Z 轴指定胶管空间目标":"请点击胶管管身或金色端点"):mode==="route"?`${state.routes[selected].pipe_id} · 拖动 X / Y / Z 轴调整路径`:`${state.routes[selected].pipe_id} · 拖动胶管两端改长度，拖动中部滑动`;}
    else{picked=null;$("pickInfo").hidden=true;}
  }
  if(pending){persistEditDraft();setStatus(pending.kind==="hose"?"胶管编辑已暂存。点击应用，生成局部候选。":"本轮编辑已暂存，可继续拖动 XYZ 或选择同一管上的其他点，完成后重新规划整根管路");}
  renderControls();renderParameters();schedule();
});
function cancelGesture(){gesture=null;picked=null;preview=null;previewComponents=null;clearEditStorage();editUndo=[];pending=null;$("pickInfo").hidden=true;renderControls();renderParameters();schedule();}
canvas.addEventListener("pointercancel",()=>{gesture=null;updateBatchPreview();schedule();});
document.addEventListener("keydown",event=>{if(event.key==="Escape"&&!busy){if(cancelDirectionEditor()){event.preventDefault();return;}cancelGesture();}});
canvas.addEventListener("wheel",event=>{event.preventDefault();const[x,y]=position(event),factor=Math.exp(-event.deltaY*.001);pan=[x-width/2-(x-width/2-pan[0])*factor,y-height/2-(y-height/2-pan[1])*factor];scale=Math.max(.005,Math.min(50,scale*factor));schedule();},{passive:false});
$("discardEdit").onclick=()=>{cancelGesture();setStatus("已取消本次预览");};
$("applyEdit").onclick=()=>pending?.kind==="hose"?job("optimize",{scope:"hose_local",pipe_id:state.routes[selected].pipe_id,edit:pending},"正在搜索胶管局部候选…"):job("edit",{pipe_id:state.routes[selected].pipe_id,edit:pending},"正在应用微调并检查约束…");
$("plan").onclick=()=>job("plan",{draft:endpointCapture(),specs:Object.fromEntries(state.pipes.map(p=>[p.pipe_id,p.spec])),parameters:Object.fromEntries(state.pipes.map(p=>[p.pipe_id,{...(p.edits||{})}]))},"正在生成规划，请等待最终工程路线…");
$("convertV3").onclick=()=>job("convert_v3",{},"正在转换并复核 v3，完成后另存工程…");
$("exportCatia").onclick=()=>job("export",{},"正在生成 CATPart，请保持 CATIA 可用…");
$("showFolder").onclick=()=>job("show_folder",{},"正在打开结果目录…");
$("openProject").onclick=()=>job("open_project",{},"请选择已保存工程或当前工程路线结果…");
$("configureStep").onclick=()=>{
  if(state.stage==="edit")job("configure",{},"正在保存当前路线并返回模型与规格…");
  else resetPanelScroll();
};
$("resultStep").onclick=()=>{
  if(state.stage!=="edit")job("resume_result",{},"正在返回已完成的规划结果…");
  else resetPanelScroll();
};
$("chooseModel").onclick=async()=>{const result=await job("choose_model",{},"请选择环境模型…");if(result?.selection_required)openProductDialog(result);};
$("productConfirm").onclick=()=>{const refs=[...productSelection];if(!refs.length){setStatus("请至少选择一个 Product 装配或 CATPart 部件","error");return;}$("productDialog").close();job("choose_model_selection",{refs},"正在导出所选环境装配或部件…");};
$("productCancel").onclick=()=>{$("productDialog").close();finishActivity("已取消环境选择","cancelled");};
$("productDialog").addEventListener("cancel",()=>finishActivity("已取消环境选择","cancelled"));
$("addPart").onclick=()=>job("add_part",{},"请选择要添加的环境零件…");
$("updatePart").onclick=()=>{const part=currentPart();if(!part){setStatus("请先选择要更新的环境零件","error");return;}job("update_part",{name:part.name},"请选择替换当前零件的模型…");};
$("partSelect").onchange=event=>selectPart(event.target.value);
for(const id of ["partRuleMode","partRuleClearance","partRuleSolid"])$(id).addEventListener("input",capturePartDraft);
$("discardPartRule").onclick=()=>{partDrafts.delete(selectedPart);renderPartPanel();renderControls();};
$("applyPartRule").onclick=()=>{
  const part=currentPart();if(!part)return;
  const ignore=$("partRuleMode").value==="ignore",input=$("partRuleClearance");
  if(!ignore&&!input.reportValidity())return;
  const clearance=ignore?Number(part.clearance??0):Number(input.value);
  if(!Number.isFinite(clearance)||clearance<0){setStatus("净空必须是非负数字，请填写后再保存。","error");return;}
  job("update_part_rule",{name:part.name,rule:{role:ignore?"ignore":"obstacle",boundary:ignore?"none":"hard",clearance,solid:$("partRuleSolid").checked}},"正在保存环境零件约束…");
};
function openNamedSources(result){
  sourceChoices=result.sources;$("sourceList").replaceChildren();
  sourceChoices.forEach((source,i)=>{const label=element("label"),check=element("input");check.type="checkbox";check.value=i;check.checked=i===0;label.append(check,document.createTextNode(" "+source.document+" / "+source.body),element("small",source.pipe_ids.join("、")));$("sourceList").append(label);});
  $("sourceDialog").showModal();finishActivity("命名点组来源已可选择");
}
$("readCatia").onclick=async()=>{const result=await job("catia_sources",{},"正在识别 CATIA 管路点组…");if(result?.sources)openNamedSources(result);};
$("sourceConfirm").onclick=()=>{const sources=[...$("sourceList").querySelectorAll("input:checked")].map(input=>sourceChoices[Number(input.value)]);$("sourceDialog").close();job("import_catia",{sources},"正在读取管路起终点与固定约束…");};
$("sourceCancel").onclick=()=>$("sourceDialog").close();
$("hangerDemo").onclick=()=>$("demoDialog").showModal();$("demoClose").onclick=()=>$("demoDialog").close();
function setEditMode(name){
  mode=name;picked=null;
  for(const key of ["route","hose","hoseXyz"])$(key+"Mode").classList.toggle("active",key===name);
  $("pickInfo").hidden=true;
  $("editHint").textContent=name==="route"?"点击管路选点，再拖动 X、Y、Z 轴。起终点、接口方向和卡扣内的直段固定。":name==="hoseXyz"?"点击胶管管身或端点，再拖动 X、Y、Z 轴。可以连续指定多个点，点击应用生成局部候选。":"拖动胶管端部改变长度，拖动中部沿管滑动。铝套长度固定并跟随，点击应用生成局部候选。";
}
for(const name of ["route","hose","hoseXyz"])$(name+"Mode").onclick=()=>{setEditMode(name);renderControls();schedule();};
$("fit").onclick=fitView;for(const view of ["iso","xy","xz","yz"])$(view).onclick=()=>{setView(view);fitView();};

async function refreshModels(){
  if(modelRequest)return modelRequest;
  modelRequest=updateModels();
  try{return await modelRequest;}finally{modelRequest=null;}
}
function displayProgress(data){
  if(!taskDisplay?.displayDir||taskDisplay.displayDir!==data.base_dir)return;
  const total=data.items.length;
  if(!total)return;
  const ready=data.items.filter(i=>i.status==="ready").length;
  const displayed=data.items.filter(i=>i.status==="ready"&&loadedModels.get(String(i.id))===i.mesh_version&&modelView.models.has(String(i.id))).length;
  const label=ready===total?"正在显示环境网格":"正在转换环境网格";
  activityStage(`${label} · 转换 ${ready}/${total}，载入视图 ${displayed}/${total} 个零件`,
                40+(35*ready+22*displayed)/total);
}
async function waitForDisplay(directory){
  if(taskDisplay)taskDisplay.displayDir=directory;
  activityStage("正在准备三维显示网格",40);
  while(true){
    const result=await refreshModels();
    if(result?.error&&(!result.directory||result.directory===directory))throw Error(result.error);
    if(result?.directory===directory&&result.ready){
      activityStage("正在绘制环境网格",98);
      await new Promise(resolve=>requestAnimationFrame(resolve));draw();
      if(modelDrawError)throw Error(modelDrawError);
      return;
    }
    await new Promise(resolve=>setTimeout(resolve,400));
  }
}
async function updateModels(){
  if(!modelView){const error="三维显示不可用：请检查浏览器硬件加速后刷新。";$("modelStatus").textContent=error;return {error};}
  let directory;
  try{
    const data=await request("/api/models");
    directory=data.base_dir;
    if(data.status==="idle")return;
    state.environment_parts=data.items;
    const currentIds=new Set(data.items.map(item=>String(item.id)));
    for(const [id,mesh] of modelView.models){
      if(currentIds.has(String(id)))continue;
      modelView.dispose(mesh);modelView.models.delete(id);loadedModels.delete(String(id));partDrafts.delete(String(id));
    }
    for(const id of partDrafts.keys())if(!currentIds.has(id))partDrafts.delete(id);
    renderPartPanel();
    $("modelName").textContent=data.items.length?data.items.map(item=>item.label||item.name).join("、"):"尚未选择模型";
    $("modelName").title=data.base_dir;
    $("modelSummary").textContent=$("modelName").textContent;
    $("modelSummary").title=$("modelName").textContent;
    displayProgress(data);
    for(const item of data.items){
      const id=String(item.id);
      if(item.status!=="ready"||(loadedModels.get(id)===item.mesh_version&&modelView.models.has(id)))continue;
      const response=await fetch(item.url,{cache:"no-store"});if(!response.ok)throw Error(`环境零件“${item.label||item.name}”的网格读取失败，请重试。`);
      const binary=await response.arrayBuffer();modelView.addModel({...item,id},binary);
      const mesh=modelView.models.get(id);mesh.opacity=.18;mesh.selected=id===selectedPart;
      loadedModels.set(id,item.mesh_version);
      displayProgress(data);
    }
    modelReady=data.status==="done"&&data.items.length>0&&data.items.every(i=>i.status==="ready");
    const errors=data.items.filter(i=>i.status==="error");
    $("modelStatus").textContent=errors.length?errors.map(i=>`${i.label||i.name}：${i.error||"读取失败，请更新零件后重试"}`).join("；"):modelReady?"":!data.items.length?"请添加环境零件":`正在读取环境模型${data.current?" · "+data.current:""}…`;
    if(data.status==="error")$("modelStatus").textContent=data.current;
    if(modelReady&&!modelFit){modelFit=true;fitView();}
    renderControls();schedule();
    return {directory,ready:modelReady,error:errors.length||data.status==="error"?$("modelStatus").textContent:""};
  }catch(error){modelReady=false;$("modelStatus").textContent=error.message;renderControls();return {directory,error:error.message};}
}
async function loadModels(){
  await refreshModels();
  setTimeout(loadModels,1800);
}
async function init(){try{
  adoptState(await request("/api/state"));
  let current=state.job;
  busy=current.status==="running";activeAction=busy?current.action:null;currentJob=current;
  renderAll();resize();fitView();loadModels();
  if(busy){
    startActivity(activeAction,current,current.started_at,"正在恢复操作进度");receiveActivity(current);
    setStatus("正在恢复后台进度…","busy");
    do{await new Promise(resolve=>setTimeout(resolve,350));current=await request("/api/job");
      receiveActivity(current);updateProgress(current);}while(current.status==="running");
    adoptState(await request("/api/state"));renderAll();fitView();
    if(current.status==="error"){
      finishActivity(current.message,current.cancelled?"cancelled":"error");throw Error(current.message);
    }
    if(current.result?.display_dir)await waitForDisplay(current.result.display_dir);
    completeVisibleAction(activeAction,current.result);
    if(current.result?.selection_required)openProductDialog(current.result);
    if(activeAction==="reference_sources"&&current.result?.source)openReferenceSources(current.result);
    if(activeAction==="catia_sources"&&current.result?.sources)openNamedSources(current.result);
    busy=false;activeAction=null;renderControls();
    setStatus(current.result?.message||"后台操作完成");
  }else if(state.environment_parts.length){
    busy=true;renderControls();
    startActivity("choose_model",{},Date.now()/1000,"正在读取三维显示网格");
    const data=await request("/api/models");
    await waitForDisplay(data.base_dir);finishActivity("环境网格已显示");
    busy=false;renderControls();setStatus("已读取工程环境");
  }else setStatus(state.stage==="edit"?(state.legacy_readonly?"已打开旧规则工程，只读查看；转换 v3 后可微调与导出":"已打开工程路线，可以微调或导出"):"已读取当前工程输入，请确认规格后生成规划");
  if(state.optimization_candidate&&taskDisplay?.outcome!=="waiting"){
    const report=state.optimization_candidate.report||{};
    startActivity("optimize",{scope:report.method==="local_hose_replan"?"hose_local":"whole"},
      Date.now()/1000-(report.elapsed_seconds||0),"候选已通过整管校核");
    completeVisibleAction("optimize",{});
  }
offerDraftRecovery();
}catch(error){busy=false;activeAction=null;renderControls();const cancelled=taskDisplay?.outcome==="cancelled";
  finishActivity(error.message,cancelled?"cancelled":"error");setStatus(error.message,cancelled?"":"error");}}
bindV24Controls();
bindEndpointControls();
init();
