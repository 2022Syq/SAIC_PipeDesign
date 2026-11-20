"use strict";
let editUndo=[], priceDraft=null, lastEditPipe=null;
function draftKey(){const r=state.routes[selected];return r&&!state.legacy_readonly?`pipe-v3:${r.pipe_id}:${r.route_version}`:null;}
function clearEditStorage(){const key=draftKey();if(key)localStorage.removeItem(key);}
function persistEditDraft(){
  try{const key=draftKey();if(key&&pending)localStorage.setItem(key,JSON.stringify({pending,undo:editUndo}));}
  catch(error){setStatus("草稿暂存失败："+error.message,"error");}
}
function offerDraftRecovery(){const key=draftKey();$("draftRecovery").hidden=!!pending||!key||!localStorage.getItem(key);}
function identifyWaypoint(hit){
  const route=state.routes[hit.index], points=[...(route.editor_waypoints||[]),...(pending?.points||[])];
  const near=points.find(p=>Math.abs(p.station-hit.station)<5&&(!hit.hoseRole||p.hose_role===hit.hoseRole));
  return near?{...hit,station:near.station,point:at(route.path,near.station),waypointId:near.id,hoseRole:near.hose_role}:hit;
}
function draftPoint(hit){
  return pending?.points?.find(p=>p.id===hit.waypointId)?.point||state.routes[selected]?.editor_waypoints?.find(p=>p.id===hit.waypointId)?.point||hit.point;
}
function commitDrag(delta){
  editUndo.push(pending?structuredClone(pending):null);
  const route=state.routes[selected], id=picked.waypointId||crypto.randomUUID(), target=add(draftPoint(picked),delta);
  const draft=pending?structuredClone(pending):{kind:picked.hoseRole?"hose":"batch"};
  draft.points||=[];draft.remove_ids||=[];
  draft.points=draft.points.filter(p=>p.id!==id);
  draft.points.push({id,station:picked.station,point:target,...(picked.hoseRole?{hose_role:picked.hoseRole}:{})});
  draft.remove_ids=draft.remove_ids.filter(key=>key!==id);
  pending=draft;picked.waypointId=id;updateBatchPreview();
}
function updateBatchPreview(){
  preview=null;previewComponents=null;
  if(pending?.kind==="hose"&&pending.center!==undefined){
    const route=state.routes[selected];
    previewComponents=makePreviewComponents(route,route.path,displayedHose());
  }
}
function visibleWaypoints(){
  const map=new Map((state.routes[selected]?.editor_waypoints||[]).map(p=>[p.id,p]));
  for(const p of pending?.points||[])map.set(p.id,p);
  for(const id of pending?.remove_ids||[])map.delete(id);
  return [...map.values()].sort((a,b)=>a.station-b.station);
}
function drawWaypoints(){if(state.stage!=="edit")return;for(const p of visibleWaypoints())pointMark(p.point,"#e9b75a",5);}
function renderWaypointList(){
  const box=$("waypointList");box.replaceChildren();
  visibleWaypoints().forEach((p,i)=>{
    const label={start:"胶管起端",end:"胶管末端",body:"胶管管身"}[p.hose_role]||"途径点";
    const row=element("div",undefined,"waypoint-row"),choose=element("button",`${label} ${i+1} · ${p.point.map(v=>v.toFixed(1)).join(", ")}`),remove=element("button","删除");
    choose.disabled=remove.disabled=busy;
    if(pending?.kind==="hose"&&!p.hose_role)choose.disabled=remove.disabled=true;
    choose.onclick=()=>{setEditMode(p.hose_role?"hoseXyz":"route");picked={station:p.station,point:at(state.routes[selected].path,p.station),waypointId:p.id,hoseRole:p.hose_role,index:selected};renderControls();schedule();};
    remove.onclick=()=>{editUndo.push(pending?structuredClone(pending):null);pending||={kind:p.hose_role?"hose":"batch"};pending.points=(pending.points||[]).filter(q=>q.id!==p.id);pending.remove_ids||=[];if(state.routes[selected].editor_waypoints.some(q=>q.id===p.id))pending.remove_ids.push(p.id);picked=null;updateBatchPreview();persistEditDraft();renderControls();schedule();};
    row.append(choose,remove);box.append(row);
  });
}
function candidateComponents(index){const c=state.optimization_candidate;return c&&candidateMatchesDraft()&&$("showCandidate").checked&&c.route.pipe_id===state.routes[index].pipe_id?c.route.components:null;}
function optimizationDraft(){return ["batch","hose"].includes(pending?.kind)?pending:null;}
function candidateMatchesDraft(){try{const edit=state.optimization_candidate?.source_edit;return edit?JSON.stringify(edit)===JSON.stringify(optimizationDraft()):!pending;}catch{return false;}}
function renderV24Controls(){
  const route=state.routes[selected],key=route?route.pipe_id+":"+route.route_version:"";
  if(key!==lastEditPipe&&!pending){lastEditPipe=key;offerDraftRecovery();}
  $("undoEdit").disabled=busy||!editUndo.length;
  $("optimizationPanel").hidden=state.stage!=="edit"||!!state.legacy_readonly;
  $("optimizeRoute").disabled=busy||!!state.legacy_readonly||!!state.environment_dirty||!(route?.editor_waypoints?.length||pending?.points?.length||pending?.kind==="hose"||pending?.remove_ids?.length);
  $("cancelOptimization").hidden=!(busy&&activeAction==="optimize");
  $("optimizationCandidate").hidden=!state.optimization_candidate;
  $("acceptOptimization").disabled=busy||!candidateMatchesDraft();$("discardOptimization").disabled=busy;
  const report=state.optimization_candidate?.report;
  if(report?.method==="local_hose_replan"){
    const a=report.before_hose,b=report.after_hose;
    $("optimizationSummary").textContent=`${report.stage} · 胶管真实弧长 ${a.length_mm.toFixed(2)} → ${b.length_mm.toFixed(2)} mm · 余量 ${a.slack_mm?.toFixed(2)??"—"} → ${b.slack_mm.toFixed(2)} mm · 途径点最大误差 ${report.waypoint_max_error_mm.toFixed(3)} mm。${report.slack_preferred&&b.slack_mm<35?` 距推荐余量 35 mm 还差 ${(35-b.slack_mm).toFixed(2)} mm。`:""}`;
  }else if(report){
    const warnings=(report.warnings_after||[]).slice(0,3).join("；");
    $("optimizationSummary").textContent=`原路线 ${report.before_length_mm.toFixed(1)} mm / ${report.before_bends} 弯 → 候选 ${report.after_length_mm.toFixed(1)} mm / ${report.after_bends} 弯；途径点最大误差 ${report.waypoint_max_error_mm.toFixed(3)} mm（上限 0.1 mm）；胶管中心沿线比例 ${(report.before_hose_ratio*100).toFixed(1)}% → ${(report.after_hose_ratio*100).toFixed(1)}%；${report.stage}，用时 ${report.elapsed_seconds.toFixed(1)} 秒；${report.all_warnings_after_count} 项提醒${warnings?"："+warnings:""}`;
    if(report.before_hose&&report.after_hose)$("optimizationSummary").textContent+=` 胶管弧长 ${report.before_hose.length_mm.toFixed(2)} → ${report.after_hose.length_mm.toFixed(2)} mm，余量 ${report.before_hose.slack_mm?.toFixed(2)??"—"} → ${report.after_hose.slack_mm?.toFixed(2)??"—"} mm。`;
  }
  $("costPreview").disabled=busy;$("downloadCosts").disabled=busy||!state.routes.length||!!pending;
  renderWaypointList();
}
function renderCostTables(){
  const box=$("costTables");box.replaceChildren();const costs=state.costs;if(!costs)return;
  box.append(element("p",`已定价小计 ¥${costs.subtotal.toFixed(2)} · ${costs.total===null?"存在待定项，暂无完整合计":`完整估算合计 ¥${costs.total.toFixed(2)}`} · 报价版本 ${costs.price_version}`));
  const sheets=[["材料参数",costs.materials,[["pipe_id","管路"],["component","组件"],["material","材料"],["spec","规格"],["outer_diameter","外径 mm"],["inner_diameter","内径 mm"],["wall_thickness","壁厚 mm"],["length_mm","长度 mm"],["minimum_bend_radius","弯曲半径边界 mm"],["radius_rule","半径判定规则"]]],
    ["成本明细",costs.details,[["pipe_id","管路"],["label","项目"],["quantity","计费数量"],["unit","单位"],["price","单价"],["amount","金额"],["status","状态"]]],
    ["单管汇总",costs.summary,[["pipe_id","管路"],["route_version","路线版本"],["subtotal","已定价小计"],["total","完整合计"],["formal_valid","正式有效"],["unresolved","待定项"]]]];
  for(const [title,rows,columns]of sheets){box.append(element("h3",title));const wrap=element("div",undefined,"table-scroll"),table=element("table"),head=element("tr");for(const[,label]of columns)head.append(element("th",label));table.append(head);for(const r of rows){const row=element("tr");for(const[key]of columns)row.append(element("td",r[key]===null||r[key]===undefined?"未提供/待确认":typeof r[key]==="number"?r[key].toFixed(2):String(r[key])));table.append(row);}wrap.append(table);box.append(wrap);}
}
function renderPriceEditor(){
  $("costLoss").value=priceDraft.loss_percent;const body=$("priceRows");body.replaceChildren();
  priceDraft.rows.forEach((row,i)=>{const tr=element("tr");for(const field of ["key","label","unit","price","estimated"]){const td=element("td"),input=field==="unit"?element("select"):element("input");if(field==="unit")for(const u of ["米","件","处"]){const o=element("option",u);o.value=u;input.append(o);}else input.type=field==="estimated"?"checkbox":field==="price"?"number":"text";if(field==="price"){input.min="0";input.step="0.01";}input.value=row[field]??"";input.checked=!!row[field];input.onchange=()=>{row[field]=field==="estimated"?input.checked:field==="price"?(input.value===""?null:Number(input.value)):input.value;if(field==="key")renderQuantityEditor();};td.append(input);tr.append(td);}const td=element("td"),remove=element("button","删除");remove.onclick=()=>{priceDraft.rows.splice(i,1);renderPriceEditor();};td.append(remove);tr.append(td);body.append(tr);});renderQuantityEditor();
}
function renderQuantityEditor(){
  const box=$("quantityRows");box.replaceChildren();
  const items=priceDraft.rows.filter(r=>r.key!=="bend"&&!r.key.startsWith("aluminum:")&&!r.key.startsWith("hose:")&&!r.key.startsWith("sleeve:"));
  for(const pipe of state.pipes){box.append(element("p",`${pipe.pipe_id} 加工/附加数量（空白为待确认）`));for(const item of items){const label=element("label",item.label+" "),input=element("input");input.type="number";input.min="0";input.step="any";input.value=priceDraft.quantities[pipe.pipe_id]?.[item.key]??"";input.onchange=()=>{priceDraft.quantities[pipe.pipe_id]||={};priceDraft.quantities[pipe.pipe_id][item.key]=input.value===""?null:Number(input.value);};label.append(input);box.append(label);}}
}
function bindV24Controls(){
  $("undoEdit").onclick=()=>{if(!editUndo.length)return;pending=editUndo.pop();picked=null;updateBatchPreview();clearEditStorage();persistEditDraft();renderControls();schedule();};
  $("restoreEditDraft").onclick=()=>{try{const data=JSON.parse(localStorage.getItem(draftKey()));pending=data.pending;editUndo=data.undo||[];if(pending?.kind==="hose")setEditMode(pending.center===undefined?"hoseXyz":"hose");updateBatchPreview();$("draftRecovery").hidden=true;renderControls();schedule();}catch(error){setStatus("草稿恢复失败："+error.message,"error");}};
  $("dropEditDraft").onclick=()=>{clearEditStorage();offerDraftRecovery();};
  $("optimizeRoute").onclick=()=>{try{job("optimize",{pipe_id:state.routes[selected].pipe_id,edit:optimizationDraft()},"正在全线重新规划，原路线保持，可随时取消…");}catch(error){setStatus(error.message,"error");}};
  $("cancelOptimization").onclick=()=>request("/api/cancel_optimization",{}).catch(error=>setStatus(error.message,"error"));
  $("showCandidate").onchange=schedule;
  $("acceptOptimization").onclick=()=>job("accept_optimization",{edit:optimizationDraft()});$("discardOptimization").onclick=()=>job("discard_optimization");
  $("costPreview").onclick=()=>{priceDraft=structuredClone(state.prices);renderPriceEditor();renderCostTables();$("costDialog").showModal();};
  $("closeCosts").onclick=()=>$("costDialog").close();
  $("addPrice").onclick=()=>{priceDraft.rows.push({key:"extra_"+Date.now(),label:"附加项目",unit:"件",price:null,estimated:true});renderPriceEditor();};
  $("savePrices").onclick=async()=>{priceDraft.loss_percent=Number($("costLoss").value);await job("prices",{prices:priceDraft},"正在保存价格快照…");};
  $("downloadCosts").onclick=async()=>{
    priceDraft.loss_percent=Number($("costLoss").value);
    if(JSON.stringify(priceDraft)!==JSON.stringify(state.prices)){
      const saved=await job("prices",{prices:priceDraft},"正在保存本次价格与数量…");if(!saved)return;
    }
    const result=await job("cost_export",{},"正在保存材料与成本清单…");
    if(result?.download){const a=element("a");a.href=result.download;a.download="材料与成本清单.xlsx";a.click();}
  };
}
