"use strict";
// Local drafts remain editable while unrelated model jobs refresh server state.
let endpointDraft=null, endpointDirty=false, endpointSlot=null, selectedCandidateId=null;
let referencePreview=null, directionTarget=null, directionReversed=false, directionPickedPointId=null;
let directionPointOrder="endpoint_to_helper";
function pickingDirectionPoint(){return directionTarget!==null&&$("directionMode").value==="two_points";}
const cloneEndpoint=value=>JSON.parse(JSON.stringify(value));
function endpointCandidate(id){return endpointDraft?.candidates.find(item=>item.id===id);}
function endpointPipe(id){return endpointDraft?.pipes.find(pipe=>pipe.pipe_id===id);}
function endpointDirectionStale(direction){
  if(direction?.mode==="line")return !endpointCandidate(direction.line_id)||!!endpointCandidate(direction.line_id).stale;
  if(direction?.mode==="two_points")return [direction.endpoint_id,direction.point_id].some(id=>!endpointCandidate(id)||endpointCandidate(id).stale);
  return false;
}
function twoPointDirection(pipe,end,pointId,reversed=false,pointOrder="endpoint_to_helper"){
  const endpoint_id=pipe?.[end+"_id"],endpoint=endpointCandidate(endpoint_id),helper=endpointCandidate(pointId);
  if(!endpoint||endpoint.kind!=="point"||endpoint.stale)throw Error("请先选择有效的端点，再设置两点方向");
  if(!helper||helper.kind!=="point"||helper.stale)throw Error("请选择有效的方向辅助点");
  const vector=helper.point.map((v,i)=>v-endpoint.point[i]),length=Math.hypot(...vector);
  if(!Number.isFinite(length)||length<=1e-9)throw Error("端点与方向辅助点坐标重合，请选择不同位置");
  const sign=(pointOrder==="helper_to_endpoint"?-1:1)*(reversed?-1:1);
  return {mode:"two_points",endpoint_id,point_id:pointId,reversed,point_order:pointOrder,vector:vector.map(v=>sign*v/length)};
}
function endpointOwner(id){
  if(!id)return null;
  for(const pipe of endpointDraft?.pipes||[])for(const end of ["start","goal"])
    if(pipe[end+"_id"]===id)return {pipe_id:pipe.pipe_id,end};
  return null;
}
function endpointEndLabel(end){return end==="start"?"起点":"终点";}
function endpointCapture(){
  if(!endpointDraft)return null;
  if(state.stage==="configure")for(const pipe of state.pipes){
    const draft=endpointPipe(pipe.pipe_id);if(!draft)continue;
    draft.pipe_spec=pipe.spec;draft.config=draft.config||{};
    draft.config.engineering_parameters={...(pipe.edits||{})};
  }
  return cloneEndpoint(endpointDraft);
}
function endpointAdopt(next,replace=false){
  if(replace||next.stage!=="configure")closeDirectionEditor();
  if(replace||!endpointDirty){
    endpointDraft=next.endpoint_draft?cloneEndpoint(next.endpoint_draft):null;
    endpointDirty=false;
  }
  if(endpointSlot&&!endpointPipe(endpointSlot.pipe_id))endpointSlot=null;
  if(!targetClamp())clampTarget=null;
  if(selectedCandidateId&&!endpointCandidate(selectedCandidateId))selectedCandidateId=null;
}
function endpointDisplayPipes(){
  if(!endpointDraft||state.stage!=="configure")return;
  const old=new Map(state.pipes.map(pipe=>[pipe.pipe_id,pipe]));
  state.pipes=endpointDraft.pipes.map(draft=>{
    const prior=old.get(draft.pipe_id),spec=draft.pipe_spec;
    const templates=cloneEndpoint(state.spec_parameter_templates||prior?.spec_parameters||{});
    const segments=clampGeometry(draft),edits=draft.config?.engineering_parameters||{};
    const applyBindings=rows=>rows.map(row=>{
      if(row.label==="固定卡扣")row.actual=segments.map(s=>s.name+(s.entry&&s.exit?"":"（待选点）")).join(" → ")||"无";
      if(row.actual_key==="required_clearance")row.actual=Object.prototype.hasOwnProperty.call(edits,"required_clearance")?edits.required_clearance:(draft.config?.required_clearance??0);
      return row;
    });
    for(const rows of Object.values(templates))applyBindings(rows);
    return {pipe_id:draft.pipe_id,spec,start:endpointCandidate(draft.start_id)?.point||null,
      goal:endpointCandidate(draft.goal_id)?.point||null,guardians:[],clamp_segments:segments,
      engineering_parameters:{...edits},edits:{...edits},
      spec_parameters:templates,parameters:applyBindings(cloneEndpoint(templates[spec]||prior?.parameters||[]))};
  });
}
function endpointChanged({rebuild=true}={}){
  if(directionTarget&&endpointPipe(directionTarget.pipe_id)?.[directionTarget.end+"_id"]!==directionTarget.endpoint_id)closeDirectionEditor();
  if(!targetClamp())clampTarget=null;
  endpointDirty=true;if(rebuild){endpointCapture();endpointDisplayPipes();renderList();renderParameters();}
  renderCandidates();renderControls();schedule();
}
function endpointSelect(id,{scroll=false,source="list"}={}){
  const candidate=endpointCandidate(id);if(!candidate||candidate.kind!=="point"||candidate.stale)return;
  if(pickingDirectionPoint()){
    if(source!=="model")return;
    try{twoPointDirection(endpointPipe(directionTarget.pipe_id),directionTarget.end,id);}
    catch(error){$("directionError").textContent=error.message;$("directionError").hidden=false;return;}
    directionPickedPointId=id;directionPointOrder="endpoint_to_helper";directionReversed=false;
    selectedCandidateId=id;updateDirectionPreview();
    setStatus(`方向辅助点：${candidate.name}`);renderCandidates();renderControls();schedule();return;
  }
  if(clampTarget){selectClampPoint(id,{scroll});return;}
  if(endpointSlot){
    const owner=endpointOwner(id);
    if(owner&&(owner.pipe_id!==endpointSlot.pipe_id||owner.end!==endpointSlot.end)){
      setStatus(`此点已用于 ${owner.pipe_id} 的${endpointEndLabel(owner.end)}`,"error");return;
    }
    endpointCapture();
    const pipe=endpointPipe(endpointSlot.pipe_id);if(!pipe)return;
    if(pipe[endpointSlot.end+"_id"]!==id){
      pipe[endpointSlot.end+"_id"]=id;
      if(pipe[endpointSlot.end+"_direction"]?.mode==="two_points")pipe[endpointSlot.end+"_direction"]=null;
      endpointDirty=true;
    }
    inspected=endpointDraft.pipes.indexOf(pipe);endpointDisplayPipes();renderList();renderParameters();
    setStatus(`${pipe.pipe_id} ${endpointEndLabel(endpointSlot.end)}：${candidate.name}`);
  }
  selectedCandidateId=id;renderCandidates();renderControls();schedule();
  if(scroll)$("candidateList").querySelector('[aria-pressed="true"]')?.scrollIntoView({block:"nearest"});
}
function endpointActivate(pipe,end){
  closeDirectionEditor();
  clampTarget=null;
  endpointSlot={pipe_id:pipe.pipe_id,end};selectedCandidateId=pipe[end+"_id"]||null;
  inspected=endpointDraft.pipes.indexOf(pipe);renderList();renderCandidates();renderParameters();renderControls();schedule();
}
function renderEndpointPipes(){
  $("pipeList").replaceChildren();$("pipeCount").textContent=endpointDraft.pipes.length;
  for(const [index,pipe] of endpointDraft.pipes.entries()){
    const card=element("div",undefined,"pipe-card endpoint-card"+(index===inspected?" active":""));card.dataset.pipeId=pipe.pipe_id;
    const row=element("div",undefined,"row");
    const enabled=element("input");enabled.type="checkbox";enabled.checked=pipe.enabled;enabled.disabled=busy;
    enabled.setAttribute("aria-label",`${pipe.pipe_id} 参与规划`);enabled.title="参与本次规划";
    enabled.onchange=()=>{pipe.enabled=enabled.checked;endpointChanged({rebuild:false});};
    const name=element("button",pipe.pipe_id,"pipe-select");name.type="button";name.onclick=()=>inspect(index);
    const remove=element("button","移除","quiet small");remove.disabled=busy;remove.setAttribute("aria-label",`移除 ${pipe.pipe_id}`);
    remove.onclick=()=>{endpointCapture();endpointDraft.pipes.splice(index,1);endpointDraft.double_clamps=(endpointDraft.double_clamps||[]).filter(pair=>pair.pipe_a!==pipe.pipe_id&&pair.pipe_b!==pipe.pipe_id);if(endpointSlot?.pipe_id===pipe.pipe_id)endpointSlot=null;inspected=Math.min(inspected,Math.max(0,endpointDraft.pipes.length-1));endpointChanged();};
    row.append(enabled,name,remove);card.append(row);
    const spec=element("select");spec.setAttribute("aria-label",`${pipe.pipe_id} 管径与材料`);
    for(const item of state.specs||[]){const option=element("option",item.label);option.value=item.id;spec.append(option);}
    spec.value=pipe.pipe_spec;spec.disabled=busy;spec.onchange=()=>{if(directionTarget?.pipe_id!==pipe.pipe_id)closeDirectionEditor();endpointCapture();pipe.pipe_spec=spec.value;endpointDirty=true;endpointDisplayPipes();inspected=index;renderList();renderCandidates();renderParameters();renderControls();};card.append(spec);
    const ends=element("div",undefined,"endpoint-slots");
    for(const end of ["start","goal"]){
      const cell=element("div",undefined,"endpoint-cell"),candidate=endpointCandidate(pipe[end+"_id"]);
      const active=endpointSlot?.pipe_id===pipe.pipe_id&&endpointSlot.end===end;
      const pick=element("button",undefined,"endpoint-slot"+(active?" active":"")+(candidate?.stale?" stale":""));pick.type="button";pick.disabled=busy;
      pick.setAttribute("aria-pressed",String(active));pick.setAttribute("aria-label",`${pipe.pipe_id} ${endpointEndLabel(end)}：${candidate?.name||"选择点"}`);
      pick.append(element("small",endpointEndLabel(end)),element("span",candidate?(candidate.stale?"请重新选择：":"")+candidate.name:"选择点"));
      pick.title=candidate?.tree_path||"从列表或模型视图中单击一个点";pick.onclick=()=>endpointActivate(pipe,end);cell.append(pick);
      const actions=element("div",undefined,"endpoint-actions");
      const direction=pipe[end+"_direction"],staleDirection=endpointDirectionStale(direction);
      const dir=element("button",staleDirection?"重选方向":direction?"方向已设置":"设置方向","quiet small"+(staleDirection?" stale":""));
      dir.disabled=busy;dir.setAttribute("aria-label",`${pipe.pipe_id} ${end==="start"?"离开":"进入"}方向`);dir.onclick=()=>openEndpointDirection(pipe.pipe_id,end);actions.append(dir);
      if(pipe[end+"_id"]){const clear=element("button","×","quiet small");clear.title="清除此端点";clear.setAttribute("aria-label",`清除 ${pipe.pipe_id} ${endpointEndLabel(end)}`);clear.disabled=busy;clear.onclick=()=>{endpointCapture();pipe[end+"_id"]=null;if(pipe[end+"_direction"]?.mode==="two_points")pipe[end+"_direction"]=null;endpointChanged();};actions.append(clear);}
      cell.append(actions);ends.append(cell);
    }
    card.append(ends,renderClampBindings(pipe));$("pipeList").append(card);
  }
}
function renderCandidates(){
  const visible=state.stage==="configure"&&!!endpointDraft;
  $("candidatePanel").hidden=!visible;$("referenceSelection").hidden=!visible||!selectedCandidateId;
  if(!visible)return;
  const points=endpointDraft.candidates.filter(item=>item.kind==="point"&&!item.stale);
  $("candidateList").hidden=$("candidateSearch").hidden=pickingDirectionPoint();
  $("candidateCount").textContent=points.length;
  $("cancelEndpointSlot").hidden=!directionTarget&&!endpointSlot&&!clampTarget;
  $("endpointTarget").textContent=pickingDirectionPoint()
    ?`正在选择 ${directionTarget.pipe_id} · ${directionTarget.end==="start"?"起点离开":"终点进入"}方向辅助点`
    :clampTarget?"正在选择 "+clampTargetLabel():endpointSlot?`正在选择 ${endpointSlot.pipe_id} · ${endpointEndLabel(endpointSlot.end)}`:"";
  $("endpointTarget").classList.toggle("active",pickingDirectionPoint()||!!endpointSlot||!!clampTarget);
  const refresh=endpointDraft.binding_refresh;$("referenceBindingStatus").hidden=!refresh;
  $("referenceBindingStatus").textContent=refresh?`上次读取：绑定候选保留 ${refresh.retained}，旧工程保留 ${refresh.legacy_retained}，失效 ${refresh.stale}；清除未使用旧候选 ${refresh.removed_unused}。${refresh.stale?"失效绑定需重新选择，不能用于规划。":""}${refresh.legacy_retained?"旧工程坐标已保留，不代表新来源已确认。":""}`:"";
  const query=$("candidateSearch").value.trim().toLocaleLowerCase(),list=$("candidateList");list.replaceChildren();
  const nameCounts=new Map();for(const p of points)nameCounts.set(p.name,(nameCounts.get(p.name)||0)+1);
  for(const p of points.filter(p=>!query||`${p.name} ${p.tree_path||""}`.toLocaleLowerCase().includes(query))){
    const owner=endpointOwner(p.id),button=element("button",undefined,"candidate-item"+(p.id===selectedCandidateId?" selected":""));
    button.type="button";button.disabled=busy;button.dataset.candidateId=p.id;button.setAttribute("aria-pressed",String(p.id===selectedCandidateId));
    const label=element("span",p.name,"candidate-name");
    if(nameCounts.get(p.name)>1)label.append(element("small",(p.tree_path||p.id).split("/").slice(-3).join(" / ")));
    const uses=owner?[owner.pipe_id+" "+endpointEndLabel(owner.end)]:[];
    for(const pipe of endpointDraft.pipes)for(const s of pipe.clamp_segments||[])
      for(const [port,name] of Object.entries(clampPortLabels))if(s[port+"_id"]===p.id)uses.push(pipe.pipe_id+" "+s.name+" "+name);
    button.append(label,element("small",uses.join("、")||"未使用","candidate-use"));
    button.title=[p.name,p.tree_path,`(${p.point.map(n=>Number(n.toFixed(2))).join(", ")}) mm`].filter(Boolean).join("\n");
    button.onclick=()=>endpointSelect(p.id);list.append(button);
  }
  if(!list.children.length)list.append(element("p",points.length?"没有匹配的点":"请读取参考点文档","hint"));
  const selected=endpointCandidate(selectedCandidateId);
  $("referenceSelection").textContent=selected?`${selected.name} · ${selected.point.map(n=>Number(n.toFixed(2))).join(", ")} mm`:"";
}
function planBlockMessage(){
  if(busy)return "后台操作尚未完成，请稍候。";
  if(directionTarget)return "请先确定或取消当前方向。";
  const reasons=[],parts=state.environment_parts||[];
  if(!modelReady){
    const failed=parts.filter(part=>part.status==="error"),ready=parts.filter(part=>part.status==="ready").length;
    if(failed.length){
      const names=failed.slice(0,3).map(part=>part.label||part.name).join("、");
      reasons.push(`环境转换失败：${names}${failed.length>3?`等 ${failed.length} 个零件`:""}（${ready}/${parts.length} 已就绪）。在“环境零件约束”中选中失败件，点击“更新零件”后重试。`);
    }else if(!parts.length)reasons.push("请先选择环境模型。");
    else if(parts.some(part=>["pending","loading"].includes(part.status)))reasons.push(`环境模型正在读取（${ready}/${parts.length} 已就绪），请稍候。`);
    else reasons.push("环境模型尚未就绪，请查看模型区的错误提示。");
  }
  const pipes=endpointDraft?endpointDraft.pipes.filter(pipe=>pipe.enabled):state.pipes;
  if(!pipes.length)reasons.push("请添加并勾选至少一根参与规划的管路。");
  if(partDrafts.size)reasons.push(`有 ${partDrafts.size} 个环境零件的约束未保存，请保存或撤销修改。`);
  if(endpointDraft)reasons.push(...pipes.flatMap(clampBlockers));
  return reasons.join(" ");
}
function endpointControls(){
  const configure=state.stage==="configure";
  $("addDraftPipe").hidden=!configure||!endpointDraft;$("saveDraft").hidden=!configure;
  for(const id of ["addDraftPipe","saveDraft","readReferences","activeReferences","environmentReferences","browseReferences","referencePath","candidateSearch","cancelEndpointSlot","chooseReferenceScope"])$(id).disabled=busy;
  $("environmentReferences").hidden=!/\.cat(?:part|product)$/i.test(state.environment_source_path||"");
  document.querySelectorAll(".endpoint-card button,.endpoint-card input,.candidate-item").forEach(node=>node.disabled=busy||node.dataset.unavailable==="true");
  $("chooseReferenceScope").hidden=!endpointDraft?.source;
  if(endpointDraft&&configure){
    const blockers=endpointDraft.pipes.filter(pipe=>pipe.enabled).flatMap(clampBlockers);
    $("plan").disabled=busy||!!directionTarget||!modelReady||!endpointDraft.pipes.some(pipe=>pipe.enabled)||partDrafts.size>0||blockers.length>0;
    $("saveDraft").disabled=busy||!!directionTarget;
    $("inputHint").textContent=blockers[0]||"";
    $("emptyHint").hidden=endpointDraft.candidates.some(p=>p.kind==="point"&&!p.stale);
    $("emptyHint").textContent="读取参考点后，可在模型中直接选点配对。";
    $("sceneSubtitle").textContent=pickingDirectionPoint()
      ?`选择 ${directionTarget.pipe_id} 的${directionTarget.end==="start"?"起点离开":"终点进入"}方向辅助点 · Esc 取消`
      :clampTarget?"选择 "+clampTargetLabel():endpointSlot?`选择 ${endpointSlot.pipe_id} 的${endpointEndLabel(endpointSlot.end)} · 单击点即可填入`:"";
    $("modeLabel").textContent="端点与规格";
    if(endpointDirty)$("projectState").textContent="配置未保存";
  }
  const blocker=configure&&$("plan").disabled?planBlockMessage():"";
  $("planBlocker").hidden=!blocker;$("planBlocker").textContent=blocker;
  $("plan").title=blocker;
}
function endpointFitPoints(){return state.stage==="configure"?(endpointDraft?.candidates||[]).filter(p=>p.kind==="point"&&!p.stale).map(p=>p.point):[];}
function endpointArrow(point,vector,incoming,color){
  if(!vector||vector.length!==3)return;const length=Math.hypot(...vector);if(!length)return;
  const dir=vector.map(v=>v/length),a=incoming?point.map((v,i)=>v-dir[i]*30):point,b=incoming?point:point.map((v,i)=>v+dir[i]*30);
  const p=project(a),q=project(b),angle=Math.atan2(q[1]-p[1],q[0]-p[0]);
  ctx.strokeStyle=color;ctx.fillStyle=color;ctx.lineWidth=2.5;ctx.beginPath();ctx.moveTo(p[0],p[1]);ctx.lineTo(q[0],q[1]);ctx.stroke();
  ctx.beginPath();ctx.moveTo(q[0],q[1]);ctx.lineTo(q[0]-9*Math.cos(angle-.4),q[1]-9*Math.sin(angle-.4));ctx.lineTo(q[0]-9*Math.cos(angle+.4),q[1]-9*Math.sin(angle+.4));ctx.closePath();ctx.fill();
}
function drawEndpointCandidates(){
  if(!endpointDraft||state.stage!=="configure")return;
  const current=endpointDraft.pipes[inspected];
  if(current)for(const end of ["start","goal"]){
    const p=endpointCandidate(current[end+"_id"]);let direction=current[end+"_direction"];
    if(directionTarget?.pipe_id===current.pipe_id&&directionTarget.end===end){
      try{direction=readEndpointDirection();}catch{direction=null;}
    }
    if(p&&!p.stale&&!endpointDirectionStale(direction))endpointArrow(p.point,direction?.vector,end==="goal",end==="start"?"#087e70":"#b65427");
  }
  const points=endpointDraft.candidates.filter(p=>p.kind==="point"&&!p.stale);
  for(const p of points){if(p.id===selectedCandidateId)continue;const owner=endpointOwner(p.id);pointMark(p.point,owner?"#367e76":"#236fbd",owner?5:4.5);}
  const chosen=endpointCandidate(selectedCandidateId);if(chosen&&!chosen.stale){
    const p=project(chosen.point);ctx.beginPath();ctx.arc(p[0],p[1],12,0,Math.PI*2);ctx.fillStyle="#f2b23b42";ctx.fill();ctx.strokeStyle="#db900f";ctx.lineWidth=2;ctx.stroke();
    pointMark(chosen.point,"#e49a13",7,chosen.name);
  }
}
function pickEndpointCandidate(x,y){
  if(!endpointDraft||state.stage!=="configure")return null;
  let best=null;for(const item of endpointDraft.candidates){if(item.kind!=="point"||item.stale)continue;
    const p=project(item.point),distance=Math.hypot(x-p[0],y-p[1]);
    if(distance<12&&(!best||distance<best.distance-.5||(Math.abs(distance-best.distance)<.5&&p[2]>best.depth)))best={id:item.id,distance,depth:p[2]};
  }return best;
}
async function inspectReferenceSource(args){
  const result=await job("reference_sources",args,"正在读取参考几何来源…");if(!result?.source)return;
  openReferenceSources(result);
}
function openReferenceSources(result){
  referencePreview=result;$("referencePath").value=result.source.path||"";
  $("referenceSourceSummary").textContent=`${result.source.path||result.source.label} · 坐标以所选文档为准`;
  $("referenceScopeSearch").value="";renderReferenceScopes(true);$("referenceDialog").showModal();
  globalThis.finishActivity?.("参考点来源已可选择");
}
function renderReferenceScopes(reset=false){
  const list=$("referenceScopeList"),query=$("referenceScopeSearch").value.toLocaleLowerCase();
  if(reset){
    const source=endpointDraft?.source,next=referencePreview?.source;
    const selected=new Set(source&&(source.path||source.label)===(next?.path||next?.label)?endpointDraft.scope_ids||[]:[]);
    list.replaceChildren();for(const scope of referencePreview?.scopes||[]){
      const label=element("label",undefined,"reference-scope"),check=element("input"),text=element("span");check.type="checkbox";check.value=scope.id;check.checked=selected.has(scope.id);
      const path=scope.tree_path||"Part",depth=Math.max(0,path.split("/").length-1)/2;
      label.style.paddingLeft=`${4+depth*18}px`;label.dataset.depth=String(depth);label.dataset.scopeId=scope.id;
      text.append(element("span",`${path==="Part"?"Part":"几何集"} · ${scope.label||scope.id}`),element("small",[scope.document,scope.occurrence_path,path].filter(Boolean).join(" / ")));
      label.append(check,text);list.append(label);
    }
  }
  for(const label of list.children)label.hidden=!label.textContent.toLocaleLowerCase().includes(query);
  if(!list.children.length)list.append(element("p","没有找到可读取的几何来源","hint"));
}
async function importReferenceScopes(scopeIds){
  const result=await job("reference_import",{path:referencePreview.source.path,scope_ids:scopeIds,draft:endpointCapture()},"正在读取候选点与方向线…");
  if(result){endpointDirty=true;renderCandidates();renderControls();if(!modelReady)fitView();}
}
function openEndpointDirection(pipeId,end){
  const pipe=endpointPipe(pipeId),saved=pipe[end+"_direction"];
  directionTarget={pipe_id:pipeId,end,endpoint_id:pipe[end+"_id"]};
  directionReversed=false;endpointSlot=null;clampTarget=null;
  directionPointOrder=saved?.point_order||(saved?.mode==="two_points"&&end==="goal"?"helper_to_endpoint":"endpoint_to_helper");
  directionPickedPointId=saved?.point_id||null;
  inspected=endpointDraft.pipes.findIndex(pipe=>pipe.pipe_id===pipeId);
  $("directionTitle").textContent=`${pipeId} · ${end==="start"?"起点离开":"终点进入"}方向`;
  const lines=(endpointDraft?.candidates||[]).filter(p=>p.kind==="line"&&!p.stale);$("directionLine").replaceChildren();
  for(const line of lines){const option=element("option",line.name);option.value=line.id;option.title=line.tree_path||line.name;$("directionLine").append(option);}
  if(!lines.length){const option=element("option","当前来源没有方向直线");option.value="";$("directionLine").append(option);}
  const endpoint=endpointCandidate(endpointPipe(pipeId)?.[end+"_id"]);
  $("directionEndpoint").textContent=endpoint?`${endpointEndLabel(end)}：${endpoint.name} · ${endpoint.point.map(v=>Number(v.toFixed(2))).join(", ")} mm`:"请先选择端点";
  const vector=saved?.vector||[1,0,0],legacy=!!saved&&["vector","legacy"].includes(saved.mode);
  $("directionLegacyOption").hidden=!legacy;$("directionLegacyOption").disabled=!legacy;
  $("directionMode").value=legacy?"legacy":saved?.mode||"two_points";
  const axisOption=[...$("directionAxis").options].find(o=>o.value.split(",").map(Number).every((n,i)=>Math.abs(n-vector[i])<1e-6));
  $("directionAxis").value=axisOption?.value||"1,0,0";
  if(saved?.line_id&&lines.some(p=>p.id===saved.line_id)){
    $("directionLine").value=saved.line_id;directionReversed=dot(endpointCandidate(saved.line_id).direction,vector)<0;
  }
  if(saved?.mode==="line"&&!lines.some(p=>p.id===saved.line_id))$("directionLine").value="";
  if(saved?.mode==="two_points")directionReversed=!!saved.reversed;
  $("directionEditor").hidden=false;updateDirectionPreview();
  renderList();renderParameters();renderCandidates();renderControls();
  $("directionMode").focus();$("directionEditor").scrollIntoView({block:"nearest"});
}
function readEndpointDirection(){
  const mode=$("directionMode").value;let vector,line_id;
  if(mode==="two_points")return twoPointDirection(endpointPipe(directionTarget?.pipe_id),directionTarget?.end,directionPickedPointId,directionReversed,directionPointOrder);
  if(mode==="legacy"){
    const saved=endpointPipe(directionTarget?.pipe_id)?.[directionTarget?.end+"_direction"];
    if(!saved||!["vector","legacy"].includes(saved.mode))throw Error("请选择方向来源");
    return cloneEndpoint(saved);
  }
  if(mode==="axis")vector=$("directionAxis").value.split(",").map(Number);
  else if(mode==="line"){
    line_id=$("directionLine").value;const line=endpointCandidate(line_id);if(!line?.direction||line.kind!=="line"||line.stale)throw Error("请选择有效的方向直线，或改用坐标轴 / 两点方向");vector=[...line.direction];
  }else throw Error("请选择方向来源");
  const length=Math.hypot(...vector);if(!vector.every(Number.isFinite)||!Number.isFinite(length)||length<1e-10)throw Error("方向向量必须为有限数值，且不能全部为 0");
  vector=vector.map(v=>v/length*(directionReversed?-1:1));return {mode,vector,...(line_id?{line_id}:{})};
}
function renderDirectionPoint(){
  const point=endpointCandidate(directionPickedPointId);
  $("directionPickedPoint").textContent=point&&!point.stale
    ?`${point.name} · ${point.point.map(v=>Number(v.toFixed(2))).join(", ")} mm`
    :"请在模型中选择方向辅助点";
}
function closeDirectionEditor(){
  if(!directionTarget)return false;
  directionTarget=null;directionPickedPointId=null;$("directionEditor").hidden=true;return true;
}
function cancelDirectionEditor(){
  if(!closeDirectionEditor())return false;
  renderCandidates();renderControls();schedule();setStatus("已取消方向设置");return true;
}
function updateDirectionPreview(){
  const mode=$("directionMode").value;$("directionAxisBox").hidden=mode!=="axis";$("directionLineBox").hidden=mode!=="line";$("directionPointsBox").hidden=mode!=="two_points";$("directionLegacyBox").hidden=mode!=="legacy";
  if(mode==="two_points")renderDirectionPoint();
  $("directionError").hidden=true;
  $("directionReverse").disabled=mode==="legacy";$("directionConfirm").disabled=false;
  $("directionReverse").setAttribute("aria-pressed",String(directionReversed));
  try{const result=readEndpointDirection();
    const fromHelper=(directionPointOrder==="helper_to_endpoint")!==directionReversed;
    const relation=mode==="two_points"?` · ${fromHelper?"辅助点 → 端点":"端点 → 辅助点"}`:"";
    $("directionPreview").textContent=`${directionTarget?.end==="start"?"离开起点":"进入终点"}：(${result.vector.map(v=>Number(v.toFixed(4))).join(", ")})${relation}${directionReversed?" · 已反向":""}`;
  }
  catch(error){$("directionPreview").textContent=error.message;$("directionConfirm").disabled=true;}
  schedule();
}
function bindEndpointControls(){
  $("browseReferences").onclick=()=>inspectReferenceSource({});
  $("readReferences").onclick=()=>{const path=$("referencePath").value.trim();if(!path){setStatus("请输入文档路径，或选择点文档","error");return;}inspectReferenceSource({path});};
  $("referencePath").onkeydown=event=>{if(event.key==="Enter")$("readReferences").click();};
  $("activeReferences").onclick=()=>inspectReferenceSource({active:true});
  $("environmentReferences").onclick=()=>{if(state.environment_source_path)inspectReferenceSource({path:state.environment_source_path});};
  $("referenceConfirm").onclick=()=>{const ids=[...$("referenceScopeList").querySelectorAll("input:checked")].map(i=>i.value);if(!ids.length){setStatus("请选择参考几何来源","error");return;}$("referenceDialog").close();importReferenceScopes(ids);};
  $("referenceCancel").onclick=()=>$("referenceDialog").close();$("referenceScopeSearch").oninput=()=>renderReferenceScopes();
  $("chooseReferenceScope").onclick=()=>inspectReferenceSource(endpointDraft?.source?.path?{path:endpointDraft.source.path}:{active:true});
  $("candidateSearch").oninput=renderCandidates;
  $("cancelEndpointSlot").onclick=()=>{if(cancelDirectionEditor())return;endpointSlot=null;clampTarget=null;renderList();renderCandidates();renderControls();schedule();};
  $("addDraftPipe").onclick=()=>{closeDirectionEditor();endpointCapture();let n=1;while(endpointPipe(`PIPE_${String(n).padStart(2,"0")}`))n++;
    endpointDraft.pipes.push({pipe_id:`PIPE_${String(n).padStart(2,"0")}`,pipe_spec:state.specs[0]?.id||"metal_9",enabled:true,start_id:null,goal_id:null,start_direction:null,goal_direction:null,clamp_segments:[],config:{}});
    inspected=endpointDraft.pipes.length-1;endpointChanged();$("pipeList").lastElementChild?.scrollIntoView({block:"nearest"});
  };
  $("saveDraft").onclick=()=>job("save_draft",{draft:endpointCapture()},"正在保存配置…");
  $("directionMode").onchange=()=>{directionReversed=false;directionPointOrder="endpoint_to_helper";updateDirectionPreview();renderCandidates();renderControls();};
  for(const id of ["directionAxis","directionLine"])$(id).oninput=()=>{directionReversed=false;updateDirectionPreview();};
  $("directionReverse").onclick=()=>{directionReversed=!directionReversed;updateDirectionPreview();};
  $("directionConfirm").onclick=()=>{try{const target=directionTarget,value=readEndpointDirection();endpointCapture();endpointPipe(target.pipe_id)[target.end+"_direction"]=value;closeDirectionEditor();endpointChanged();}catch(error){$("directionError").textContent=error.message;$("directionError").hidden=false;}};
  $("directionCancel").onclick=cancelDirectionEditor;
}
