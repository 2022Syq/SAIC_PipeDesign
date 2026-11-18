"use strict";
// Manage the existing hard-waypoint list; candidate geometry stays server-owned.
let hangerSelectionPipeId=null;
function hangerState(pipe){
  if(pipe?.hanger_state)return pipe.hanger_state;
  return Object.prototype.hasOwnProperty.call(pipe?.config||{},"required_hangers")?(pipe.config.required_hangers.length?"selected":"none"):"unset";
}
function hangerItems(pipe){
  if(Array.isArray(pipe?.hanger_ids))return pipe.hanger_ids.map(id=>({...endpointCandidate(id),id}));
  return (pipe?.config?.required_hangers||[]).map(item=>({...item,legacy:true}));
}
function hangerPlannerBindings(identities){
  const items=identities.map(endpointCandidate),counts=new Map();
  for(const item of items)counts.set(item.name,(counts.get(item.name)||0)+1);
  return new Map(items.map(item=>[item.id,counts.get(item.name)>1&&!item.legacy?`${item.name} [${item.id}]`:item.name]));
}
function hangerChangeAllowed(pipe,nextIdentities){
  const current=hangerPlannerBindings(pipe.hanger_ids||[]),next=hangerPlannerBindings(nextIdentities);
  const clamps=[...new Set((endpointDraft?.double_clamps||[]).filter(clamp=>["a","b"].some(side=>{
    if(clamp["pipe_"+side]!==pipe.pipe_id)return false;
    const name=clamp["guardian_"+side],identity=[...current].find(([,value])=>value===name)?.[0];
    return identity==null||next.get(identity)!==name;
  })).map(clamp=>clamp.name))];
  if(!clamps.length)return true;
  setStatus(`挂点仍被双管夹 ${clamps.join("、")} 引用，此操作会改变其绑定；请保留原挂点绑定。`,"error");return false;
}
function setHangerState(pipe,state){
  if(!hangerChangeAllowed(pipe,[]))return;
  endpointCapture();pipe.hanger_ids=[];pipe.hanger_state=state;hangerSelectionPipeId=null;
  endpointChanged();setStatus(`${pipe.pipe_id}：${state==="none"?"已明确确认本管无挂点":"挂点已清空，请重新选择或明确确认本管无挂点"}`);
}
function moveHanger(pipe,index,delta){
  const to=index+delta;if(to<0||to>=pipe.hanger_ids.length)return;
  endpointCapture();[pipe.hanger_ids[index],pipe.hanger_ids[to]]=[pipe.hanger_ids[to],pipe.hanger_ids[index]];endpointChanged();
}
function removeHanger(pipe,index){
  if(!hangerChangeAllowed(pipe,pipe.hanger_ids.filter((_,i)=>i!==index)))return;
  endpointCapture();pipe.hanger_ids.splice(index,1);pipe.hanger_state=pipe.hanger_ids.length?"selected":"unset";endpointChanged();
}
function activateHangerSelection(pipe){
  endpointCapture();endpointSlot=null;hangerSelectionPipeId=pipe.pipe_id;selectedCandidateId=null;
  inspected=endpointDraft.pipes.indexOf(pipe);renderList();renderCandidates();renderParameters();renderControls();schedule();
}
function selectHangerCandidate(identity,{scroll=false}={}){
  const pipe=endpointPipe(hangerSelectionPipeId),candidate=endpointCandidate(identity);
  if(!pipe||candidate?.kind!=="point"||candidate.stale)return;
  if((pipe.hanger_ids||[]).includes(identity)){setStatus(`${pipe.pipe_id} 已选择此挂点`,"error");return;}
  const nextIdentities=[...(pipe.hanger_ids||[]),identity];if(!hangerChangeAllowed(pipe,nextIdentities))return;
  endpointCapture();pipe.hanger_ids=nextIdentities;pipe.hanger_state="selected";selectedCandidateId=identity;
  endpointChanged();
  const overlap=[pipe.start_id,pipe.goal_id].map(endpointCandidate).some(point=>point&&Math.hypot(...point.point.map((v,i)=>v-candidate.point[i]))<1e-9);
  setStatus(overlap?`${pipe.pipe_id} 挂点与本管端点重合，存在固定区冲突；请调整选择。`:`${pipe.pipe_id} 已添加第 ${pipe.hanger_ids.length} 个挂点：${candidate.name}`,overlap?"error":undefined);
  if(scroll)$("candidateList").querySelector('[aria-pressed="true"]')?.scrollIntoView({block:"nearest"});
}
function renderHangerBindings(pipe){
  const box=element("div",undefined,"hanger-bindings"),state=hangerState(pipe),items=hangerItems(pipe);
  const row=element("div",undefined,"row"),label=element("span",state==="unset"?"挂点：未设置":state==="none"?"挂点：已明确无挂点":`挂点：已选择 ${items.length} 个`,"hanger-state"+(state==="unset"?" stale":""));
  row.append(label);box.append(row);
  const actions=element("div",undefined,"button-row hanger-actions");
  const pick=element("button","选择挂点","quiet small");pick.type="button";pick.setAttribute("aria-pressed",String(hangerSelectionPipeId===pipe.pipe_id));pick.onclick=()=>activateHangerSelection(pipe);
  const none=element("button","本管无挂点","quiet small");none.type="button";none.setAttribute("aria-pressed",String(state==="none"));none.onclick=()=>setHangerState(pipe,"none");
  const clear=element("button","清空","quiet small");clear.type="button";clear.dataset.unavailable=String(!items.length);clear.disabled=busy||!items.length;clear.onclick=()=>setHangerState(pipe,"unset");
  actions.append(pick,none,clear);box.append(actions);
  for(const [index,item] of items.entries()){
    const entry=element("div",undefined,"hanger-item"+(item.stale?" stale":""));
    entry.append(element("span",`${index+1}. ${item.name||"无效引用"}${item.stale?" · 来源失效，请移除后重选":""}`,"hanger-name"));
    entry.append(element("small",item.legacy?`旧工程挂点 · ${item.tree_path||pipe.pipe_id}`:item.tree_path||item.document||"当前参考来源","hanger-source"));
    const buttons=element("div",undefined,"hanger-order-actions");
    for(const [text,delta] of [["上移",-1],["下移",1]]){
      const button=element("button",text,"quiet small");button.type="button";button.setAttribute("aria-label",`${pipe.pipe_id} 挂点 ${index+1} ${text}`);
      button.dataset.unavailable=String(index+delta<0||index+delta>=items.length);button.disabled=busy||button.dataset.unavailable==="true";button.onclick=()=>moveHanger(pipe,index,delta);buttons.append(button);
    }
    const remove=element("button","移除","quiet small");remove.type="button";remove.setAttribute("aria-label",`移除 ${pipe.pipe_id} 挂点 ${index+1}`);remove.onclick=()=>removeHanger(pipe,index);buttons.append(remove);entry.append(buttons);box.append(entry);
  }
  if(state==="unset")box.append(element("p","规划前请选择挂点，或点击“本管无挂点”。","hint"));
  return box;
}
