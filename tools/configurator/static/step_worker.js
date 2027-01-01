/* 在独立线程内加载 Open Cascade。每次导入结束或取消时由页面销毁线程，释放 CAD 内存。 */
"use strict";

class StepError extends Error {}

// 每个实体或独立壳体单独保留。装配中相互接触的车轮和轮轴不能按坐标合并。
function compactModel(result) {
  if (!result.success || !result.meshes?.length)
    throw new StepError("没有可测量的实体或曲面，请检查 STEP 文件是否完整、是否包含三维几何。");
  const parts=result.meshes.filter(m=>m.index.array.length && m.attributes.position.array.length);
  if (!parts.length) throw new StepError("模型中没有可显示的曲面。");
  if (parts.length>10000) throw new StepError("零件超过 1 万件，请简化装配后重试。");
  const count=parts.reduce((sum,m)=>sum+m.index.array.length/3,0);
  const stride=Math.ceil(count/12000), outlines=new Float64Array(Math.ceil(count/stride)*9);
  const weight=m=>Math.min(16384,m.attributes.position.array.length/3);
  const ratio=Math.min(1,300000/parts.reduce((sum,m)=>sum+weight(m),0));
  const meshes=[], names=[];
  let face=0, offset=0;
  for (const part of parts) {
    const xyz=part.attributes.position.array, indices=part.index.array;
    if (xyz.length%3 || indices.length%3 || !xyz.every(Number.isFinite) ||
        !indices.every(i=>Number.isInteger(i) && i>=0 && 3*i<xyz.length))
      throw new StepError("模型含无效的三角面或顶点坐标。");
    // 用可重复的蓄水池抽样限制预览开销，始终保留六个方向的真实极值点。
    const limit=Math.max(32,Math.floor(weight(part)*ratio));
    const ids=[], lo=[0,0,0], hi=[0,0,0];
    let seed=1;
    for (let j=0;j<xyz.length;j+=3) {
      for (let k=0;k<3;k++) {
        if (xyz[j+k]<xyz[lo[k]+k]) lo[k]=j;
        if (xyz[j+k]>xyz[hi[k]+k]) hi[k]=j;
      }
      seed=(Math.imul(seed,1664525)+1013904223)>>>0;
      const slot=j/3<limit?j/3:Math.floor(seed/4294967296*(j/3+1));
      if (slot<limit) ids[slot]=j;
    }
    if (xyz.length>limit*3)
      for (const j of [...lo,...hi]) if (!ids.includes(j)) ids.push(j);
    meshes.push(ids.map(j=>[xyz[j],xyz[j+1],xyz[j+2]]));
    names.push((part.name || "").slice(0,80));
    for (let i=0;i<indices.length;i+=3,face++) {
      if (face%stride) continue;
      for (let k=0;k<3;k++) {
        const j=indices[i+k]*3;
        outlines[offset++]=xyz[j];
        outlines[offset++]=xyz[j+1];
        outlines[offset++]=xyz[j+2];
      }
    }
  }
  return {meshes,names,outlines,count};
}

function readStep(occt,bytes) {
  const header=new TextDecoder().decode(bytes.subarray(0,256));
  if (!/^\s*ISO-10303-21\s*;/i.test(header))
    throw new StepError("文件头无效，请导出标准 STEP 文件，不能直接修改扩展名。");
  if (!/END-ISO-10303-21\s*;/i.test(new TextDecoder().decode(bytes.subarray(-65536))))
    throw new StepError("文件被截断，缺少 STEP 结束标记。");
  // OCCT 读取 STEP 内的单位和装配变换，统一以毫米输出，再进行轮组拟合。
  const result=occt.ReadStepFile(bytes,{linearUnit:"millimeter",linearDeflectionType:"absolute_value",
    linearDeflection:0.15,angularDeflection:0.15});
  return compactModel(result);
}

if (typeof module!=="undefined" && module.exports) module.exports={readStep,compactModel};
else self.onmessage=async({data:file})=>{
  let occt;
  try {
    // 离线版的 JS 和 WASM 由打包脚本内嵌，本地和 Pages 只读取同源资源。
    if (!self.stepWasm) importScripts("occt/occt-import-js.js");
    occt=await occtimportjs(self.stepWasm?
      {wasmBinary:Uint8Array.from(atob(self.stepWasm),c=>c.charCodeAt(0))}:
      {locateFile:name=>"occt/"+name});
  } catch (error) {
    console.error("STEP 解析器加载失败",error);
    postMessage({error:"STEP 解析器加载失败，请检查 WebAssembly 支持或重新下载完整配置器。"});
    return;
  }
  try {
    postMessage({status:"正在解析 STEP 装配并生成预览，复杂模型可能需要较长时间，可关闭取消。"});
    const model=readStep(occt,new Uint8Array(await file.arrayBuffer()));
    postMessage(model,[model.outlines.buffer]);
  } catch (err) {
    postMessage({error:err instanceof StepError?err.message:
      "模型损坏或解析内存不足，请检查文件或简化装配。"});
  }
};
