/* Exercise the shipped UI's completion gates independent of elapsed time. */
"use strict";
const assert=require("node:assert/strict"),fs=require("node:fs"),vm=require("node:vm"),path=require("node:path");
const source=fs.readFileSync(path.join(__dirname,"../pipe_ui/static/app.js"),"utf8");
const nodes=new Map(),frames=[];
const context={assert,requestAnimationFrame:callback=>frames.push(callback),
  $:id=>{if(!nodes.has(id))nodes.set(id,{dataset:{}});return nodes.get(id);},
  frames,loadedModels:new Map(),modelView:{models:new Map()},modelReady:false};
vm.createContext(context);
vm.runInContext(source.slice(source.indexOf("let taskDisplay="),source.indexOf("let serverSpecs="))+
  source.slice(source.indexOf("function completeVisibleAction("),source.indexOf("function renderControls("))+
  source.slice(source.indexOf("function displayProgress("),source.indexOf("async function waitForDisplay(")),context);
vm.runInContext(`
  startActivity("choose_model",{},1000,"读取环境");
  completeVisibleAction("choose_model",{selection_required:true});
  assert.equal(taskDisplay.outcome,"waiting");
  assert.ok($("taskBar").value<100);
  startActivity("choose_model_selection",{},1200,"导出");
  assert.equal(taskDisplay.started,1000);
  taskDisplay.displayDir="environment";
  const items=[{id:"a",status:"ready",mesh_version:"a1"},{id:"b",status:"ready",mesh_version:"b1"}];
  displayProgress({base_dir:"environment",items});
  assert.ok($("taskStage").textContent.includes("转换 2/2，载入视图 0/2"));
  assert.ok($("taskBar").value<100);
  loadedModels.set("a","a1");modelView.models.set("a",{});
  displayProgress({base_dir:"environment",items});
  assert.ok($("taskStage").textContent.includes("载入视图 1/2"));
  finishActivity("网格读取失败","error");
  assert.equal(taskDisplay.outcome,"error");assert.ok($("taskBar").value<100);

  startActivity("reference_import",{},10,"测量");
  receiveActivity({status:"running",percent:52,progress_unit:"个几何对象",
    progress:{message:"测量",completed:1,total:2}});
  assert.ok($("taskStage").textContent.includes("1 / 2 个几何对象"));
  completeVisibleAction("reference_import",{});
  assert.equal($("taskBar").value,52);
  frames.shift()();assert.equal($("taskBar").value,100);

  for(const scope of ["whole","hose_local"]){
    startActivity("optimize",{scope},123,"搜索");
    completeVisibleAction("optimize",{});
    assert.equal(taskDisplay.outcome,"waiting");assert.equal($("taskBar").value,95);
    assert.match($("taskStage").textContent,/接受候选后保存/);
    startActivity("accept_optimization",{},456,"确认候选");
    assert.equal(taskDisplay.started,123);
    receiveActivity({action:"accept_optimization",status:"running",percent:94,progress:{message:"正在保存"}});
    assert.ok($("taskBar").value>=95&&$("taskBar").value<100);
    completeVisibleAction("accept_optimization",{message:"已保存"});
    frames.shift()();assert.equal($("taskBar").value,100);
  }
  startActivity("plan",{},123,"校核");activityStage("保存",96);finishActivity("保存失败","error");
  assert.equal($("taskBar").value,96);
`,context);
console.log("Workbench progress, validation and display gates passed");
