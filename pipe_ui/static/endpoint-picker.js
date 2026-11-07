"use strict";
// Local drafts remain editable while unrelated model jobs refresh server state.
let endpointDraft=null, endpointDirty=false, endpointSlot=null, selectedCandidateId=null;
let referencePreview=null, directionTarget=null, directionReversed=false;
const cloneEndpoint=value=>JSON.parse(JSON.stringify(value));
function endpointCandidate(id){return endpointDraft?.candidates.find(item=>item.id===id);}
function endpointPipe(id){return endpointDraft?.pipes.find(pipe=>pipe.pipe_id===id);}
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
  if(replace||!endpointDirty){
    endpointDraft=next.endpoint_draft?cloneEndpoint(next.endpoint_draft):null;
    endpointDirty=false;
  }
  if(endpointSlot&&!endpointPipe(endpointSlot.pipe_id))endpointSlot=null;
  if(selectedCandidateId&&!endpointCandidate(selectedCandidateId))selectedCandidateId=null;
}
function endpointDisplayPipes(){
  if(!endpointDraft||state.stage!=="configure")return;
  const old=new Map(state.pipes.map(pipe=>[pipe.pipe_id,pipe]));
  state.pipes=endpointDraft.pipes.map(draft=>{
    const prior=old.get(draft.pipe_id),spec=draft.pipe_spec;
    const templates=cloneEndpoint(state.spec_parameter_templates||prior?.spec_parameters||{});
    const guardians=draft.config?.required_hangers||[],edits=draft.config?.engineering_parameters||{};
    const applyBindings=rows=>rows.map(row=>{
      if(row.label==="固定挂点")row.actual=guardians.map(g=>g.name).join("、")||"无";
      if(row.actual_key==="required_clearance")row.actual=Object.prototype.hasOwnProperty.call(edits,"required_clearance")?edits.required_clearance:(draft.config?.required_clearance??0);
      return row;
    });
    for(const rows of Object.values(templates))applyBindings(rows);
    return {pipe_id:draft.pipe_id,spec,start:endpointCandidate(draft.start_id)?.point||null,
      goal:endpointCandidate(draft.goal_id)?.point||null,guardians,
      engineering_parameters:{...edits},edits:{...edits},
      spec_parameters:templates,parameters:applyBindings(cloneEndpoint(templates[spec]||prior?.parameters||[]))};
  });
}
function endpointChanged({rebuild=true}={}){
  endpointDirty=true;if(rebuild){endpointCapture();endpointDisplayPipes();renderList();renderParameters();}
  renderCandidates();renderControls();schedule();
}
function endpointSelect(id,{scroll=false}={}){
  const candidate=endpointCandidate(id);if(!candidate||candidate.kind!=="point"||candidate.stale)return;
  if(endpointSlot){
    const owner=endpointOwner(id);
    if(owner&&(owner.pipe_id!==endpointSlot.pipe_id||owner.end!==endpointSlot.end)){
      setStatus(`此点已用于 ${owner.pipe_id} 的${endpointEndLabel(owner.end)}`,"error");return;
    }
    endpointCapture();
    const pipe=endpointPipe(endpointSlot.pipe_id);if(!pipe)return;
    if(pipe[endpointSlot.end+"_id"]!==id){pipe[endpointSlot.end+"_id"]=id;endpointDirty=true;}
    inspected=endpointDraft.pipes.indexOf(pipe);endpointDisplayPipes();renderList();renderParameters();
    setStatus(`${pipe.pipe_id} ${endpointEndLabel(endpointSlot.end)}：${candidate.name}`);
  }
  selectedCandidateId=id;renderCandidates();renderControls();schedule();
  if(scroll)$("candidateList").querySelector('[aria-pressed="true"]')?.scrollIntoView({block:"nearest"});
}
function endpointActivate(pipe,end){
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
    remove.onclick=()=>{endpointCapture();endpointDraft.pipes.splice(index,1);if(endpointSlot?.pipe_id===pipe.pipe_id)endpointSlot=null;inspected=Math.min(inspected,Math.max(0,endpointDraft.pipes.length-1));endpointChanged();};
    row.append(enabled,name,remove);card.append(row);
    const spec=element("select");spec.setAttribute("aria-label",`${pipe.pipe_id} 管径与材料`);
    for(const item of state.specs||[]){const option=element("option",item.label);option.value=item.id;spec.append(option);}
    spec.value=pipe.pipe_spec;spec.disabled=busy;spec.onchange=()=>{endpointCapture();pipe.pipe_spec=spec.value;endpointDirty=true;endpointDisplayPipes();inspected=index;renderList();renderParameters();renderControls();};card.append(spec);
    const ends=element("div",undefined,"endpoint-slots");
    for(const end of ["start","goal"]){
      const cell=element("div",undefined,"endpoint-cell"),candidate=endpointCandidate(pipe[end+"_id"]);
      const active=endpointSlot?.pipe_id===pipe.pipe_id&&endpointSlot.end===end;
      const pick=element("button",undefined,"endpoint-slot"+(active?" active":"")+(candidate?.stale?" stale":""));pick.type="button";pick.disabled=busy;
      pick.setAttribute("aria-pressed",String(active));pick.setAttribute("aria-label",`${pipe.pipe_id} ${endpointEndLabel(end)}：${candidate?.name||"选择点"}`);
      pick.append(element("small",endpointEndLabel(end)),element("span",candidate?(candidate.stale?"请重新选择：":"")+candidate.name:"选择点"));
      pick.title=candidate?.tree_path||"从列表或模型视图中单击一个点";pick.onclick=()=>endpointActivate(pipe,end);cell.append(pick);
      const actions=element("div",undefined,"endpoint-actions");
      const direction=pipe[end+"_direction"],staleDirection=direction?.mode==="line"&&endpointCandidate(direction.line_id)?.stale;
      const dir=element("button",staleDirection?"重选方向":direction?"方向已设置":"设置方向","quiet small"+(staleDirection?" stale":""));
      dir.disabled=busy;dir.setAttribute("aria-label",`${pipe.pipe_id} ${end==="start"?"离开":"进入"}方向`);dir.onclick=()=>openEndpointDirection(pipe.pipe_id,end);actions.append(dir);
      if(pipe[end+"_id"]){const clear=element("button","×","quiet small");clear.title="清除此端点";clear.setAttribute("aria-label",`清除 ${pipe.pipe_id} ${endpointEndLabel(end)}`);clear.disabled=busy;clear.onclick=()=>{endpointCapture();pipe[end+"_id"]=null;endpointChanged();};actions.append(clear);}
      cell.append(actions);ends.append(cell);
    }
    card.append(ends);$("pipeList").append(card);
  }
}
function renderCandidates(){
  const visible=state.stage==="configure"&&!!endpointDraft;
  $("candidatePanel").hidden=!visible;$("referenceSelection").hidden=!visible||!selectedCandidateId;
  if(!visible)return;
  const points=endpointDraft.candidates.filter(item=>item.kind==="point"&&!item.stale);
  $("candidateCount").textContent=points.length;
  $("cancelEndpointSlot").hidden=!endpointSlot;
  $("endpointTarget").textContent=endpointSlot?`正在选择 ${endpointSlot.pipe_id} · ${endpointEndLabel(endpointSlot.end)}`:"先选择管路的起点或终点";
  $("endpointTarget").classList.toggle("active",!!endpointSlot);
  const query=$("candidateSearch").value.trim().toLocaleLowerCase(),list=$("candidateList");list.replaceChildren();
  const nameCounts=new Map();for(const p of points)nameCounts.set(p.name,(nameCounts.get(p.name)||0)+1);
  for(const p of points.filter(p=>!query||`${p.name} ${p.tree_path||""}`.toLocaleLowerCase().includes(query))){
    const owner=endpointOwner(p.id),button=element("button",undefined,"candidate-item"+(p.id===selectedCandidateId?" selected":""));
    button.type="button";button.disabled=busy;button.dataset.candidateId=p.id;button.setAttribute("aria-pressed",String(p.id===selectedCandidateId));
    const label=element("span",p.name,"candidate-name");
    if(nameCounts.get(p.name)>1)label.append(element("small",(p.tree_path||p.id).split("/").slice(-3).join(" / ")));
    button.append(label,element("small",owner?`${owner.pipe_id} ${endpointEndLabel(owner.end)}`:"未使用","candidate-use"));
    button.title=[p.name,p.tree_path,`(${p.point.map(n=>Number(n.toFixed(2))).join(", ")}) mm`].filter(Boolean).join("\n");
    button.onclick=()=>endpointSelect(p.id);list.append(button);
  }
  if(!list.children.length)list.append(element("p",points.length?"没有匹配的点":"请读取参考点文档","hint"));
  const selected=endpointCandidate(selectedCandidateId);
  $("referenceSelection").textContent=selected?`${selected.name} · ${selected.point.map(n=>Number(n.toFixed(2))).join(", ")} mm`:"";
}
function endpointControls(){
  const configure=state.stage==="configure";
  $("addDraftPipe").hidden=!configure||!endpointDraft;$("saveDraft").hidden=!configure;
  for(const id of ["addDraftPipe","saveDraft","readReferences","activeReferences","browseReferences","referencePath","candidateSearch","cancelEndpointSlot","chooseReferenceScope"])$(id).disabled=busy;
  document.querySelectorAll(".endpoint-card button,.endpoint-card input,.candidate-item").forEach(node=>node.disabled=busy);
  $("chooseReferenceScope").hidden=!endpointDraft?.source;
  if(endpointDraft&&configure){
    $("plan").disabled=busy||!modelReady||!endpointDraft.pipes.some(pipe=>pipe.enabled)||partDrafts.size>0;
    $("inputHint").textContent="先选起点或终点槽位，再单击列表或模型中的点。";
    $("emptyHint").hidden=endpointDraft.candidates.some(p=>p.kind==="point"&&!p.stale);
    $("emptyHint").textContent="读取参考点后，可在模型中直接选点配对。";
    $("sceneSubtitle").textContent=endpointSlot?`选择 ${endpointSlot.pipe_id} 的${endpointEndLabel(endpointSlot.end)} · 单击点即可填入`:"单击参考点查看，选择端点槽位后配对";
    $("modeLabel").textContent="端点与规格";
    if(endpointDirty)$("projectState").textContent="配置未保存";
  }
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
  if(current)for(const end of ["start","goal"]){const p=endpointCandidate(current[end+"_id"]),direction=current[end+"_direction"],staleLine=direction?.mode==="line"&&endpointCandidate(direction.line_id)?.stale;if(p&&!p.stale&&!staleLine)endpointArrow(p.point,direction?.vector,end==="goal",end==="start"?"#087e70":"#b65427");}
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
async function inspectReferenceSource(args,chooseScope=false){
  const result=await job("reference_sources",args,"正在读取参考几何来源…");if(!result?.source)return;
  referencePreview=result;$("referencePath").value=result.source.path||"";
  const scopes=result.scopes||[];
  const recommendations=scopes.filter(scope=>scope.recommended);
  if(!chooseScope&&recommendations.length===1){await importReferenceScopes([recommendations[0].id]);return;}
  $("referenceScopeSearch").value="";renderReferenceScopes(true);$("referenceDialog").showModal();
}
function renderReferenceScopes(reset=false){
  const list=$("referenceScopeList"),query=$("referenceScopeSearch").value.toLocaleLowerCase();
  if(reset){list.replaceChildren();for(const scope of referencePreview?.scopes||[]){
    const label=element("label",undefined,"reference-scope"),check=element("input");check.type="checkbox";check.value=scope.id;check.checked=!!scope.recommended;
    label.append(check,element("span",scope.label||scope.id));list.append(label);
  }}
  for(const label of list.children)label.hidden=!label.textContent.toLocaleLowerCase().includes(query);
  if(!list.children.length)list.append(element("p","没有找到可读取的几何来源","hint"));
}
async function importReferenceScopes(scopeIds){
  const result=await job("reference_import",{path:referencePreview.source.path,scope_ids:scopeIds,draft:endpointCapture()},"正在读取候选点与方向线…");
  if(result){endpointDirty=true;renderCandidates();renderControls();if(!modelReady)fitView();}
}
function openEndpointDirection(pipeId,end){
  directionTarget={pipe_id:pipeId,end};directionReversed=false;const saved=endpointPipe(pipeId)?.[end+"_direction"];
  $("directionTitle").textContent=`${pipeId} · ${end==="start"?"起点离开":"终点进入"}方向`;
  const lines=(endpointDraft?.candidates||[]).filter(p=>p.kind==="line"&&!p.stale);$("directionLine").replaceChildren();
  for(const line of lines){const option=element("option",line.name);option.value=line.id;option.title=line.tree_path||line.name;$("directionLine").append(option);}
  if(!lines.length){const option=element("option","当前来源没有方向直线");option.value="";$("directionLine").append(option);}
  const vector=saved?.vector||[1,0,0];["X","Y","Z"].forEach((axis,i)=>$("direction"+axis).value=vector[i]);
  const mode=saved?.mode==="line"&&lines.some(p=>p.id===saved.line_id)?"line":saved?.mode==="axis"?"axis":"vector";
  $("directionMode").value=saved?mode:"axis";
  const axisOption=[...$("directionAxis").options].find(o=>o.value.split(",").map(Number).every((n,i)=>Math.abs(n-vector[i])<1e-6));
  $("directionAxis").value=axisOption?.value||"1,0,0";
  if(saved?.line_id&&lines.some(p=>p.id===saved.line_id)){
    $("directionLine").value=saved.line_id;directionReversed=dot(endpointCandidate(saved.line_id).direction,vector)<0;
  }
  $("directionError").hidden=true;updateDirectionPreview();$("directionDialog").showModal();
}
function readEndpointDirection(){
  const mode=$("directionMode").value;let vector,line_id;
  if(mode==="axis")vector=$("directionAxis").value.split(",").map(Number);
  else if(mode==="line"){
    line_id=$("directionLine").value;const line=endpointCandidate(line_id);if(!line?.direction)throw Error("请选择方向直线，或改用坐标轴 / XYZ 向量");vector=[...line.direction];
  }else{const values=["X","Y","Z"].map(axis=>$("direction"+axis).value.trim());if(values.some(v=>v===""))throw Error("请填写 X、Y、Z 三个方向分量");vector=values.map(Number);}
  const length=Math.hypot(...vector);if(!vector.every(Number.isFinite)||!Number.isFinite(length)||length<1e-10)throw Error("方向向量必须为有限数值，且不能全部为 0");
  vector=vector.map(v=>v/length*(directionReversed?-1:1));return {mode,vector,...(line_id?{line_id}:{})};
}
function updateDirectionPreview(){
  const mode=$("directionMode").value;$("directionAxisBox").hidden=mode!=="axis";$("directionLineBox").hidden=mode!=="line";$("directionVectorBox").hidden=mode!=="vector";
  $("directionReverse").setAttribute("aria-pressed",String(directionReversed));
  try{const result=readEndpointDirection();$("directionPreview").textContent=`${directionTarget?.end==="start"?"离开起点":"进入终点"}：(${result.vector.map(v=>Number(v.toFixed(4))).join(", ")})${directionReversed?" · 已反向":""}`;}
  catch(error){$("directionPreview").textContent=error.message;}
}
function bindEndpointControls(){
  $("browseReferences").onclick=()=>inspectReferenceSource({});
  $("readReferences").onclick=()=>{const path=$("referencePath").value.trim();if(!path){setStatus("请输入文档路径，或选择点文档","error");return;}inspectReferenceSource({path});};
  $("referencePath").onkeydown=event=>{if(event.key==="Enter")$("readReferences").click();};
  $("activeReferences").onclick=()=>inspectReferenceSource({active:true});
  $("referenceConfirm").onclick=()=>{const ids=[...$("referenceScopeList").querySelectorAll("input:checked")].map(i=>i.value);if(!ids.length){setStatus("请选择参考几何来源","error");return;}$("referenceDialog").close();importReferenceScopes(ids);};
  $("referenceCancel").onclick=()=>$("referenceDialog").close();$("referenceScopeSearch").oninput=()=>renderReferenceScopes();
  $("chooseReferenceScope").onclick=()=>inspectReferenceSource(endpointDraft?.source?.path?{path:endpointDraft.source.path}:{active:true},true);
  $("candidateSearch").oninput=renderCandidates;
  $("cancelEndpointSlot").onclick=()=>{endpointSlot=null;renderList();renderCandidates();renderControls();schedule();};
  $("addDraftPipe").onclick=()=>{endpointCapture();let n=1;while(endpointPipe(`PIPE_${String(n).padStart(2,"0")}`))n++;
    endpointDraft.pipes.push({pipe_id:`PIPE_${String(n).padStart(2,"0")}`,pipe_spec:state.specs[0]?.id||"metal_9",enabled:true,start_id:null,goal_id:null,start_direction:null,goal_direction:null,config:{}});
    inspected=endpointDraft.pipes.length-1;endpointChanged();$("pipeList").lastElementChild?.scrollIntoView({block:"nearest"});
  };
  $("saveDraft").onclick=()=>job("save_draft",{draft:endpointCapture()},"正在保存配置草稿…");
  $("directionMode").onchange=()=>{directionReversed=false;updateDirectionPreview();};
  for(const id of ["directionAxis","directionLine","directionX","directionY","directionZ"])$(id).oninput=()=>{directionReversed=false;updateDirectionPreview();};
  $("directionReverse").onclick=()=>{directionReversed=!directionReversed;updateDirectionPreview();};
  $("directionConfirm").onclick=()=>{try{const value=readEndpointDirection();endpointCapture();endpointPipe(directionTarget.pipe_id)[directionTarget.end+"_direction"]=value;$("directionDialog").close();endpointChanged();}catch(error){$("directionError").textContent=error.message;$("directionError").hidden=false;}};
  $("directionCancel").onclick=()=>$("directionDialog").close();
}
