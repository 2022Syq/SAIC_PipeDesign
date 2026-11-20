"use strict";
// Only candidate IDs are saved in the editable assignment. Coordinates come from the catalogue.
let clampTarget=null;
const clampPortLabels={entry:"A 入口",exit:"B 出口"};

function clampGeometry(pipe){
  return (pipe.clamp_segments||[]).map(s=>({
    id:s.id,name:s.name,entry:endpointCandidate(s.entry_id)?.point||null,exit:endpointCandidate(s.exit_id)?.point||null
  }));
}
function clampBlockers(pipe){
  const problems=[];
  for(const segment of pipe.clamp_segments||[]){
    const title=pipe.pipe_id+" "+segment.name;
    for(const [port,label] of Object.entries(clampPortLabels)){
      const candidate=endpointCandidate(segment[port+"_id"]);
      if(!candidate)problems.push(title+" 缺少 "+label+"。");
      else if(candidate.stale)problems.push(title+" "+label+" 来源已失效，请重新选择。");
    }
    const length=clampLength(segment);
    if(length!==null&&length<=1e-9)problems.push(title+" 的 A 入口与 B 出口重合，请重新选点。");
  }
  return problems;
}
function clampLength(segment){
  const a=endpointCandidate(segment.entry_id),b=endpointCandidate(segment.exit_id);
  return a&&b?Math.hypot(...a.point.map((n,i)=>n-b.point[i])):null;
}
function targetClamp(){
  return endpointPipe(clampTarget?.pipe_id)?.clamp_segments?.find(s=>s.id===clampTarget?.id);
}
function clampTargetLabel(){
  return clampTarget?clampTarget.pipe_id+" · "+targetClamp()?.name+" · "+clampPortLabels[clampTarget.port]:"";
}
function activateClamp(pipe,segment,port){
  closeDirectionEditor();
  endpointCapture();endpointSlot=null;clampTarget={pipe_id:pipe.pipe_id,id:segment.id,port};
  selectedCandidateId=segment[port+"_id"];inspected=endpointDraft.pipes.indexOf(pipe);
  renderList();renderCandidates();renderParameters();renderControls();schedule();
}
function addClamp(pipe){
  endpointCapture();
  const segments=pipe.clamp_segments||=[];
  let n=1;while(segments.some(s=>s.name==="卡扣"+n))n++;
  const segment={id:crypto.randomUUID(),name:"卡扣"+n,entry_id:null,exit_id:null};
  segments.push(segment);activateClamp(pipe,segment,"entry");endpointChanged();
}
function selectClampPoint(identity,{scroll=false}={}){
  const segment=targetClamp(),candidate=endpointCandidate(identity);
  if(!segment||candidate?.kind!=="point"||candidate.stale)return;
  const {port,pipe_id}=clampTarget,otherPort=port==="entry"?"exit":"entry";
  const other=endpointCandidate(segment[otherPort+"_id"]);
  if(other&&Math.hypot(...other.point.map((n,i)=>n-candidate.point[i]))<=1e-9){
    setStatus(pipe_id+" "+segment.name+" 的 A 入口与 B 出口重合，请选择不同位置。","error");return;
  }
  endpointCapture();segment[port+"_id"]=identity;selectedCandidateId=identity;
  clampTarget=other?null:{...clampTarget,port:otherPort};
  endpointChanged();
  setStatus(clampTarget?"请选择 "+clampTargetLabel():pipe_id+" "+segment.name+" 已选定，长度 "+clampLength(segment).toFixed(2)+" mm");
  if(scroll)$("candidateList").querySelector('[aria-pressed="true"]')?.scrollIntoView({block:"nearest"});
}
function moveClamp(pipe,index,delta){
  const list=pipe.clamp_segments,to=index+delta;
  if(to<0||to>=list.length)return;
  endpointCapture();[list[index],list[to]]=[list[to],list[index]];endpointChanged();
}
function swapClamp(segment){
  endpointCapture();[segment.entry_id,segment.exit_id]=[segment.exit_id,segment.entry_id];
  clampTarget=null;endpointChanged();
}
function linkedPair(pipe,segment){
  return (endpointDraft.double_clamps||[]).find(pair=>["a","b"].some(side=>
    pair["pipe_"+side]===pipe.pipe_id&&pair["clamp_"+side]===segment.id));
}
function removeClamp(pipe,index){
  const segment=pipe.clamp_segments[index],pair=linkedPair(pipe,segment);
  if(pair){setStatus("请先解除 "+pair.name+" 的双管夹配对，再删除 "+segment.name+"。","error");return;}
  endpointCapture();if(clampTarget?.pipe_id===pipe.pipe_id&&clampTarget.id===segment.id)clampTarget=null;
  pipe.clamp_segments.splice(index,1);endpointChanged();
}
function clampButton(text,label,action,available=true){
  const b=element("button",text,"quiet small");b.type="button";b.setAttribute("aria-label",label);
  b.dataset.unavailable=String(!available);b.disabled=busy||!available;b.onclick=action;return b;
}
function renderPairControl(box,pipe,segment){
  const pair=linkedPair(pipe,segment);
  if(pair){
    const side=pair.pipe_a===pipe.pipe_id?"b":"a",partner=endpointPipe(pair["pipe_"+side]);
    const name=partner?.clamp_segments.find(s=>s.id===pair["clamp_"+side])?.name||"卡扣已移除";
    box.append(element("small","双管夹 · "+pair["pipe_"+side]+" "+name,"hanger-source"),
      clampButton("解除配对","解除 "+pair.name+" 配对",()=>{
        endpointCapture();endpointDraft.double_clamps=endpointDraft.double_clamps.filter(item=>item!==pair);endpointChanged();
      }));
    return;
  }
  const options=[];
  for(const other of endpointDraft.pipes)if(other!==pipe){
    for(const s of other.clamp_segments||[])if(!linkedPair(other,s))options.push({other,s});
  }
  if(!options.length)return;
  const select=element("select");select.setAttribute("aria-label",pipe.pipe_id+" "+segment.name+" 双管夹配对");
  const placeholder=element("option","选择另一根管的卡扣配对…");placeholder.value="";select.append(placeholder);
  options.forEach(({other,s},i)=>{const o=element("option",other.pipe_id+" · "+s.name);o.value=String(i);select.append(o);});
  select.disabled=busy;select.onchange=()=>{
    if(select.value==="")return;
    const {other,s}=options[Number(select.value)];
    const pairs=endpointDraft.double_clamps||=[];
    let n=1;while(pairs.some(item=>item.name==="双管夹"+n))n++;
    endpointCapture();pairs.push({name:"双管夹"+n,pipe_a:pipe.pipe_id,clamp_a:segment.id,
      pipe_b:other.pipe_id,clamp_b:s.id});endpointChanged();
  };
  box.append(select);
}
function renderClampBindings(pipe){
  const box=element("div",undefined,"hanger-bindings"),segments=pipe.clamp_segments||[];
  const head=element("div",undefined,"row");
  head.append(element("span",segments.length?"卡扣通过顺序":"本管无卡扣","hanger-state"),
    clampButton("添加卡扣","为 "+pipe.pipe_id+" 添加卡扣",()=>addClamp(pipe)));box.append(head);
  for(const [index,segment] of segments.entries()){
    const item=element("div",undefined,"hanger-item"),length=clampLength(segment);
    item.append(element("span","第 "+(index+1)+" 只 · "+segment.name+(length===null?"":" · "+length.toFixed(2)+" mm"),"hanger-name"));
    const ports=element("div",undefined,"endpoint-slots");
    for(const [port,label] of Object.entries(clampPortLabels)){
      const candidate=endpointCandidate(segment[port+"_id"]);
      const active=clampTarget?.pipe_id===pipe.pipe_id&&clampTarget.id===segment.id&&clampTarget.port===port;
      const pick=element("button",undefined,"endpoint-slot"+(active?" active":"")+(candidate?.stale?" stale":""));
      pick.type="button";pick.disabled=busy;pick.setAttribute("aria-pressed",String(active));
      pick.setAttribute("aria-label",pipe.pipe_id+" "+segment.name+" "+label+"："+(candidate?.name||"选择点"));
      pick.append(element("small",label),element("span",(candidate?.stale?"重选：":"")+(candidate?.name||"选择点")));
      pick.title=candidate?.tree_path||label;pick.onclick=()=>activateClamp(pipe,segment,port);ports.append(pick);
    }
    const actions=element("div",undefined,"hanger-order-actions"),title=pipe.pipe_id+" "+segment.name+" ";
    actions.append(clampButton("交换 A/B",title+"交换入口和出口",()=>swapClamp(segment),!!(segment.entry_id&&segment.exit_id)),
      clampButton("上移",title+"上移",()=>moveClamp(pipe,index,-1),index>0),
      clampButton("下移",title+"下移",()=>moveClamp(pipe,index,1),index+1<segments.length),
      clampButton("删除",title+"删除",()=>removeClamp(pipe,index)));
    item.append(ports,actions);renderPairControl(item,pipe,segment);box.append(item);
  }
  return box;
}
