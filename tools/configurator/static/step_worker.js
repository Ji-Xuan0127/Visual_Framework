/* 在独立线程内加载 Open Cascade。每次导入结束或取消时由页面销毁线程，释放 CAD 内存。 */
"use strict";

class StepError extends Error {}

// 密集装配中的孔、螺纹会占用大部分随机样本。按包围盒中心向各方向取最外点，
// 在六个立方体投影面上分别分格，保留滚子顶部和轮缘，不依赖用户选择的竖直轴。
function surfaceSamples(xyz,lo,hi,side) {
  const center=lo.map((j,k)=>(xyz[j+k]+xyz[hi[k]+k])/2);
  const depth=new Float64Array(6*side*side);
  const ids=new Int32Array(depth.length).fill(-1);
  const cell=v=>Math.min(side-1,Math.floor((1+v)*side/2));
  const p=[0,0,0];
  for (let j=0;j<xyz.length;j+=3) {
    let axis=0;
    for (let k=0;k<3;k++) {
      p[k]=xyz[j+k]-center[k];
      if (Math.abs(p[k])>Math.abs(p[axis])) axis=k;
    }
    const d=Math.abs(p[axis]);
    if (!d) continue;
    const face=2*axis+(p[axis]>0?1:0);
    const index=(face*side+cell(p[(axis+1)%3]/d))*side+cell(p[(axis+2)%3]/d);
    const r2=p[0]*p[0]+p[1]*p[1]+p[2]*p[2];
    if (r2>depth[index]) { depth[index]=r2; ids[index]=j; }
  }
  return ids;
}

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
    // 即使方向采样每个格子都非空，也不突破单件 16384 点加六个极值点的上限。
    const side=xyz.length>limit*3?Math.min(40,Math.floor(Math.sqrt(limit/2))):0;
    const reservoir=Math.min(limit,16384-6*side*side);
    const ids=[], lo=[0,0,0], hi=[0,0,0];
    let seed=1;
    for (let j=0;j<xyz.length;j+=3) {
      for (let k=0;k<3;k++) {
        if (xyz[j+k]<xyz[lo[k]+k]) lo[k]=j;
        if (xyz[j+k]>xyz[hi[k]+k]) hi[k]=j;
      }
      seed=(Math.imul(seed,1664525)+1013904223)>>>0;
      const slot=j/3<reservoir?j/3:Math.floor(seed/4294967296*(j/3+1));
      if (slot<reservoir) ids[slot]=j;
    }
    if (xyz.length>reservoir*3) {
      const kept=new Set(ids);
      for (const j of [...lo,...hi,...surfaceSamples(xyz,lo,hi,side)]) {
        if (j>=0 && !kept.has(j)) { kept.add(j); ids.push(j); }
      }
    }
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
