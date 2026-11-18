/* Run with Node. Exercise the shipped assembly selector without CATIA. */
"use strict";
const fs=require("node:fs"),vm=require("node:vm"),assert=require("node:assert/strict"),path=require("node:path");
const source=fs.readFileSync(path.join(__dirname,"../pipe_ui/static/app.js"),"utf8");
const begin=source.indexOf("function productRef("),end=source.indexOf("function productTreeRow(");
assert.ok(begin>=0&&end>begin);
const inputs=new Map(),scope={assert,inputs,document:{querySelectorAll:()=>[...inputs.values()]}};
vm.createContext(scope);
vm.runInContext("let productSelection=new Set(),productParents=new Map(),productNodeMap=new Map();\n"+source.slice(begin,end),scope);
vm.runInContext(`
  const root={ref:'Product',kind:'Product',selectable:true,children:[
    {ref:'Product/Products/1',kind:'Part',selectable:true,children:[]},
    {ref:'Product/Products/2',kind:'Product',selectable:true,children:[
      {ref:'Product/Products/2/Products/1',kind:'Part',selectable:true,children:[]}
    ]},
    {ref:'Product/Products/3',kind:'Part',selectable:false,children:[]}
  ]};
  indexProductTree([root]);
  for(const ref of productNodeMap.keys())inputs.set(ref,{dataset:{productRef:ref},checked:false,disabled:false});
  syncProductChecks();
  assert.equal(inputs.get('Product/Products/3').disabled,true,'nonselectable state survives synchronization');
  setProductSelection('Product/Products/1',true);
  setProductSelection('Product/Products/2/Products/1',true);
  assert.equal(productSelection.size,2,'sibling leaf CATParts are independently selectable');
  setProductSelection('Product/Products/2',true);
  assert.equal(productSelection.has('Product/Products/1'),true);
  assert.equal(productSelection.has('Product/Products/2/Products/1'),false,'parent cancels nested leaf');
  assert.equal(inputs.get('Product/Products/2/Products/1').disabled,true);
  setProductSelection('Product/Products/2/Products/1',true);
  assert.equal(productSelection.has('Product/Products/2'),true,'blocked child cannot silently deselect parent');
  assert.equal(productSelection.has('Product/Products/2/Products/1'),false);
  setProductSelection('Product',true);
  assert.deepEqual([...productSelection],['Product'],'whole assembly cancels every child');
  assert.equal(inputs.get('Product/Products/1').disabled,true);
  assert.equal(inputs.get('Product/Products/2').disabled,true);
  setProductSelection('Product',false);
  assert.equal(inputs.get('Product/Products/1').disabled,false,'unselecting root enables children again');
  assert.equal(inputs.get('Product/Products/2/Products/1').disabled,false);
  setProductSelection('Product/Products/3',true);
  assert.equal(productSelection.size,0,'nonselectable nodes remain rejected');
`,scope);
new vm.Script(source,{filename:"app.js"});
console.log("Assembly selection behavior checks passed");
