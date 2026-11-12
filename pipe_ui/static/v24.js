"use strict";
let editUndo=[], previewMarks=null, priceDraft=null, lastEditPipe=null;
function readEditSettings(){
  const settings={tolerance_mm:Number($("waypointTolerance").value),influence_mm:Number($("influence").value),max_deviation_mm:Number($("maxDeviation").value)};
  if(Object.values(settings).some(v=>!Number.isFinite(v)||v<=0)||settings.influence_mm<30||settings.influence_mm>2000)throw Error("请输入有效的编辑参数，影响范围为 30–2000 mm");
  return settings;
}
function draftKey(){const r=state.routes[selected];return r&&!state.legacy_readonly?`pipe-v3:${r.pipe_id}:${r.route_version}`:null;}
function clearEditStorage(){const key=draftKey();if(key)localStorage.removeItem(key);}
function persistEditDraft(){
  try{const key=draftKey();if(key&&pending)localStorage.setItem(key,JSON.stringify({pending,undo:editUndo,settings:readEditSettings()}));}
  catch(error){setStatus("草稿暂存失败："+error.message,"error");}
}
function offerDraftRecovery(){const key=draftKey();$("draftRecovery").hidden=!!pending||!key||!localStorage.getItem(key);}
function identifyWaypoint(hit){
  const route=state.routes[hit.index], points=[...(route.editor_waypoints||[]),...(pending?.points||[])];
  const near=points.find(p=>Math.abs(p.station-hit.station)<5);
  return near?{...hit,station:near.station,point:at(route.path,near.station),waypointId:near.id}:hit;
}
function draftPoint(hit){
  return pending?.points?.find(p=>p.id===hit.waypointId)?.point||state.routes[selected]?.editor_waypoints?.find(p=>p.id===hit.waypointId)?.point||hit.point;
}
function commitDrag(delta){
  editUndo.push(pending?structuredClone(pending):null);
  const route=state.routes[selected], id=picked.waypointId||crypto.randomUUID(), target=add(draftPoint(picked),delta);
  const draft=pending?.kind==="batch"?structuredClone(pending):{kind:"batch",points:[],remove_ids:[]};
  draft.points=draft.points.filter(p=>p.id!==id);
  draft.points.push({id,station:picked.station,point:target});
  draft.remove_ids=draft.remove_ids.filter(key=>key!==id);draft.settings=readEditSettings();
  pending=draft;picked.waypointId=id;updateBatchPreview();
}
function previewKernel(s,center,low,high){if(s<=low||s>=high)return 0;const t=Math.abs(s-center)/(s<=center?center-low:high-center);return 1-10*t**3+15*t**4-6*t**5;}
function solveOffsets(matrix, offsets){
  const a=matrix.map((row,i)=>[...row,...offsets[i]]),n=a.length;
  for(let i=0;i<n;i++){
    let pivot=i;for(let j=i+1;j<n;j++)if(Math.abs(a[j][i])>Math.abs(a[pivot][i]))pivot=j;
    [a[i],a[pivot]]=[a[pivot],a[i]];
    if(Math.abs(a[i][i])<1e-9)throw Error("途径点过密，请移动已有点");
    const divisor=a[i][i];for(let k=i;k<n+3;k++)a[i][k]/=divisor;
    for(let j=0;j<n;j++)if(j!==i){const f=a[j][i];for(let k=i;k<n+3;k++)a[j][k]-=f*a[i][k];}
  }return a.map(row=>row.slice(n));
}
function updateBatchPreview(delta=null){
  const route=state.routes[selected];if(!route)return;
  if(pending?.kind==="hose")return;
  const settings=readEditSettings(), removed=pending?.remove_ids||[];
  const map=new Map((route.editor_waypoints||[]).filter(p=>!removed.includes(p.id)).map(p=>[p.id,{...p}]));
  const active=new Set((pending?.points||[]).map(p=>p.id));
  for(const p of pending?.points||[])map.set(p.id,p);
  if(delta&&picked){const id=picked.waypointId||"gesture";active.add(id);map.set(id,{id,station:picked.station,point:add(draftPoint(picked),delta)});}
  if(!pending&&!delta){preview=null;previewComponents=null;previewMarks=null;return;}
  const bounds=p=>{
    let low=Math.max(route.editLimits[0],p.station-settings.influence_mm),high=Math.min(route.editLimits[1],p.station+settings.influence_mm);
    for(const[a,b]of route.fixedIntervals||[]){if(p.station>=a&&p.station<=b)throw Error("挂点保护区不可拖动");if(b<p.station)low=Math.max(low,b);if(a>p.station)high=Math.min(high,a);}
    if(p.station-low<=5||high-p.station<=5)throw Error("选点过于靠近固定区域");
    return {...p,low,high,offset:sub(p.point,at(route.path,p.station))};
  };
  const changed=[...map.values()].filter(p=>active.has(p.id)).map(bounds),regions=[];
  for(const p of [...changed].sort((a,b)=>a.low-b.low)){const last=regions.at(-1);if(last&&p.low<=last[1])last[1]=Math.max(last[1],p.high);else regions.push([p.low,p.high]);}
  const points=[...changed];
  for(const p of map.values())if(!active.has(p.id)){const region=regions.find(([a,b])=>a<p.station&&p.station<b);if(region){const q=bounds(p);q.low=Math.max(q.low,region[0]);q.high=Math.min(q.high,region[1]);points.push(q);}}
  if(!points.length){preview=null;previewComponents=null;return;}
  const weights=solveOffsets(points.map(p=>points.map(q=>previewKernel(p.station,q.station,q.low,q.high))),points.map(p=>p.offset));
  const marks=[...route.stations,...points.flatMap(p=>[p.low,p.station,p.high])];
  for(const p of points)for(let s=p.low;s<p.high;s+=8)marks.push(s);
  previewMarks=[...new Set(marks)].sort((a,b)=>a-b);
  preview=previewMarks.map(s=>points.reduce((point,p,i)=>add(point,mul(weights[i],previewKernel(s,p.station,p.low,p.high))),at(route.path,s)));
  const cut=(a,b)=>[at(preview,a,previewMarks),...preview.filter((p,i)=>previewMarks[i]>a&&previewMarks[i]<b),at(preview,b,previewMarks)];
  previewComponents=route.components.map(c=>({...c,path:cut(c.start_s,c.end_s)}));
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
    const row=element("div",undefined,"waypoint-row"),choose=element("button",`途径点 ${i+1} · ${p.point.map(v=>v.toFixed(1)).join(", ")}`),remove=element("button","删除");
    choose.disabled=remove.disabled=busy;
    choose.onclick=()=>{picked={station:p.station,point:at(state.routes[selected].path,p.station),waypointId:p.id,index:selected};schedule();};
    remove.onclick=()=>{editUndo.push(pending?structuredClone(pending):null);pending=pending?.kind==="batch"?pending:{kind:"batch",points:[],remove_ids:[]};pending.points=pending.points.filter(q=>q.id!==p.id);if(state.routes[selected].editor_waypoints.some(q=>q.id===p.id))pending.remove_ids.push(p.id);picked=null;updateBatchPreview();persistEditDraft();renderControls();schedule();};
    row.append(choose,remove);box.append(row);
  });
}
function candidateComponents(index){const c=state.optimization_candidate;return c&&$("showCandidate").checked&&c.route.pipe_id===state.routes[index].pipe_id?c.route.components:null;}
function optimizationDraft(){return pending?.kind==="batch"?{...pending,settings:readEditSettings()}:null;}
function candidateMatchesDraft(){try{const edit=state.optimization_candidate?.source_edit;return edit?JSON.stringify(edit)===JSON.stringify(optimizationDraft()):!pending;}catch{return false;}}
function renderV24Controls(){
  const route=state.routes[selected],key=route?route.pipe_id+":"+route.route_version:"";
  if(key!==lastEditPipe&&!pending){lastEditPipe=key;const options=route?.edit_settings||{};$("influence").value=options.influence_mm||200;$("waypointTolerance").value=options.tolerance_mm||0.1;$("maxDeviation").value=options.max_deviation_mm||10;offerDraftRecovery();}
  $("undoEdit").disabled=busy||!editUndo.length;
  for(const id of ["waypointTolerance","maxDeviation","resetEditSettings"])$(id).disabled=busy;
  $("optimizationPanel").hidden=state.stage!=="edit"||!!state.legacy_readonly;
  $("optimizeRoute").disabled=busy||!!state.legacy_readonly||(!!pending&&pending.kind!=="batch")||!(route?.editor_waypoints?.length||pending?.points?.length);
  $("cancelOptimization").hidden=!(busy&&activeAction==="optimize");
  $("optimizationCandidate").hidden=!state.optimization_candidate;
  $("acceptOptimization").disabled=busy||!candidateMatchesDraft();$("discardOptimization").disabled=busy;
  const report=state.optimization_candidate?.report;
  if(report){
    const names={tolerance_mm:"途径点容差",max_deviation_mm:"额外偏移",influence_mm:"影响范围"};
    const relaxed=Object.entries(report.settings_relaxed||{}).map(([key,value])=>`${names[key]} ${Number(value.requested.toFixed(2))}→${Number(value.effective.toFixed(2))} mm`);
    const warningItems=report.warnings_after||[],warnings=warningItems.slice(0,3).join("；"),more=warningItems.length>3?`；另有 ${warningItems.length-3} 项`:"";
    $("optimizationSummary").textContent=`原路线 ${report.before_length_mm.toFixed(1)} mm / ${report.before_bends} 弯 → 候选 ${report.after_length_mm.toFixed(1)} mm / ${report.after_bends} 弯；途径点最大误差 ${report.waypoint_max_error_mm.toFixed(2)} mm，最大实测偏移 ${report.max_observed_deviation_mm.toFixed(2)} mm；路线问题 ${report.path_issues_before}→${report.path_issues_after} 项，全部提示 ${report.all_warnings_before_count}→${report.all_warnings_after_count} 项；${relaxed.length?`已放宽${relaxed.join("、")}；`:"未放宽参数；"}${warnings?`仍有提醒：${warnings}${more}`:"当前校核无剩余提醒"}`;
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
  for(const id of ["influence","waypointTolerance","maxDeviation"])$(id).addEventListener("change",()=>{try{updateBatchPreview();persistEditDraft();schedule();}catch(error){setStatus(error.message,"error");}});
  $("resetEditSettings").onclick=()=>{$("influence").value=200;$("waypointTolerance").value=0.1;$("maxDeviation").value=10;updateBatchPreview();persistEditDraft();schedule();};
  $("restoreEditDraft").onclick=()=>{try{const data=JSON.parse(localStorage.getItem(draftKey()));pending=data.pending;editUndo=data.undo||[];$("influence").value=data.settings.influence_mm;$("waypointTolerance").value=data.settings.tolerance_mm;$("maxDeviation").value=data.settings.max_deviation_mm;updateBatchPreview();$("draftRecovery").hidden=true;renderControls();schedule();}catch(error){setStatus("草稿恢复失败："+error.message,"error");}};
  $("dropEditDraft").onclick=()=>{clearEditStorage();offerDraftRecovery();};
  $("optimizeRoute").onclick=()=>{try{job("optimize",{pipe_id:state.routes[selected].pipe_id,settings:readEditSettings(),edit:optimizationDraft()},"正在局部优化，原路线保持，可随时取消…");}catch(error){setStatus(error.message,"error");}};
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
