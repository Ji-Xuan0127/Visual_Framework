"use strict";

const assert=require("node:assert/strict");
const test=require("node:test");
const fs=require("node:fs");
const path=require("node:path");
const step=require("../static/step_import.js");
const {readStep,compactModel}=require("../static/step_worker.js");
const spec=require("../manifest.json").deployment.chassis;
const parser=require("../static/occt/occt-import-js.js")();

// Open Cascade 生成的底板和独立圆柱轮，轮半径 76 mm，宽 36 mm。
// 四轮中心为 (±250,±250)，三轮按半径 250 mm 等距排列，后者用英寸导出。
const load=async name=>readStep(await parser,fs.readFileSync(path.join(__dirname,name)));
const four=load("omni4.step");

function square(model) {
  assert.equal(model.selected.length,4);
  const g=model.geometry;
  assert.ok(Math.abs(g.wheel_distance_mm-250*Math.SQRT2)<0.01);
  assert.ok(Math.abs(g.wheel_radius_mm-76)<0.01);
  assert.ok(!g.nonSquare && !g.lowConfidence && g.deviation<0.01);
  assert.ok(step.checkGeometry(g,spec).result);
}

test("毫米 STEP 四轮装配保留各实体和预览三角面",async()=>{
  const {meshes,outlines,count,names}=await four;
  assert.equal(meshes.length,5);
  assert.equal(names.length,5);
  assert.ok(count>100 && outlines.length===count*9);
  square(step.analyze(meshes));
});

test("英寸 STP 三轮装配自动换算成毫米",async()=>{
  const {meshes}=await load("omni3-inch.stp");
  const {selected,geometry:g}=step.analyze(meshes,"Z",3);
  assert.equal(selected.length,3);
  assert.ok(Math.abs(g.wheel_distance_mm-250)<0.01 && Math.abs(g.wheel_radius_mm-76)<0.01);
  assert.ok(g.error<0.001 && !g.lowConfidence);
  assert.equal(step.geometry(selected),null);
  assert.equal(step.analyze(meshes).geometry,null);
  assert.equal(step.convert("triangle",500),500/Math.sqrt(3));
});

test("切换 Y-up 和 X-up，排除上装和悬空轮",async()=>{
  const {meshes}=await four;
  for (const [axis,rotate] of [["Y",([x,y,z])=>[y,z,x]],["X",([x,y,z])=>[z,x,y]]]) {
    const parts=[...meshes,...meshes.map(m=>m.map(([x,y,z])=>[x,y,z+500]))];
    square(step.analyze(parts.map(m=>m.map(rotate)),axis));
  }
});

test("四轮长方形报警",async()=>{
  const {meshes}=await four;
  const {geometry:g}=step.analyze(meshes.map(m=>m.map(([x,y,z])=>[x,y-Math.sign(y)*100,z])));
  assert.ok(g.deviation<0.01 && g.nonSquare);
  assert.equal(g.ratios.length,4);
});

// 不包含实车 CAD 数据。用独立轮片、单侧凸台及密集内圈复现旧版偏差。
function wheel(angle,distance,radius) {
  const c=Math.cos(angle),s=Math.sin(angle),points=[];
  function ring(axial,r,n,notch=false) {
    for (let i=0;i<n;i++) {
      const theta=(i+0.37)*2*Math.PI/n;
      const u=r*Math.cos(theta),z=r*Math.sin(theta);
      if (notch && z>radius-2) continue;
      points.push([500+c*(distance+axial)-s*u,-300+s*(distance+axial)+c*u,90+z]);
    }
  }
  for (const a of [-18,18]) ring(a,radius,83,true);
  ring(20,20,80);
  for (let i=0;i<110;i++) ring(i%2?10:-10,radius-1,90);
  return points;
}

test("单侧轮毂、轮缘缺口和密集内圈不偏移 L 和 r，任意安装角不吸附默认值",()=>{
  for (const [angle,L,r] of [[0,353.88,76],[17.244,328.6,65.7],[45,353.89,76.12]]) {
    const meshes=Array.from({length:4},(_,i)=>wheel(angle*Math.PI/180+i*Math.PI/2,L,r));
    const {geometry:g}=step.analyze(meshes);
    assert.ok(Math.abs(g.wheel_distance_mm-L)<0.001);
    assert.ok(Math.abs(g.wheel_radius_mm-r)<0.001);
    assert.ok(g.ordered.every(p=>Math.abs(p.cz-90)<0.001));
    const nominal=step.nominalGeometry(g,spec);
    if (L===328.6) assert.equal(nominal,null);
    else assert.deepEqual(nominal,{wheel_distance_mm:353.88,wheel_radius_mm:76});
    assert.ok(Math.abs(g.wheel_radius_mm-r)<0.001);
  }
});

test("双排滚子按方向测量接触高度，轮片对称面不受两侧外缘不等高影响",()=>{
  const points=[];
  for (const a of [-15,-8,8,15]) for (let i=0;i<180;i++) {
    const theta=i*Math.PI/90;
    points.push([a,70*Math.cos(theta),70*Math.sin(theta)]);
  }
  for (const side of [-1,1]) for (let i=0;i<360;i++) {
    const theta=i*Math.PI/180;
    const r=76+side*0.12-0.6*(1+side*Math.cos(13*theta));
    points.push([side*10+(side>0?0.5:0),r*Math.cos(theta),r*Math.sin(theta)]);
  }
  const p=step.fitWheel(points,0);
  assert.ok(p.rolling && p.rimSpread>0.15);
  assert.ok(Math.abs(p.cx)<0.001);
  assert.ok(Math.abs(p.radius-76)<0.15);
});

test("几何差异超限、三轮或手动测量不提供原车标称选项",async()=>{
  assert.equal(step.nominalGeometry(null,spec),null);
  const {meshes}=await load("omni3-inch.stp");
  assert.equal(step.nominalGeometry(step.analyze(meshes,"Z",3).geometry,spec),null);
  assert.equal(step.nominalGeometry(step.analyze((await four).meshes).geometry,spec),null);
});

test("复杂实体的抽样保留极值点，接触的两个实体不焊接",()=>{
  const xyz=Array.from({length:20000},(_,i)=>[i,i%3,i%4]).flat();
  const part={attributes:{position:{array:xyz}},index:{array:[0,1,2]}};
  const {meshes}=compactModel({success:true,meshes:[part,part]});
  assert.equal(meshes.length,2);
  assert.ok(meshes[0].length<=16390);
  assert.equal(Math.max(...meshes[0].map(p=>p[0])),19999);
});

test("无效文件头、截断、空装配和非法坐标均报错",async()=>{
  const occt=await parser;
  for (const value of ["","solid invalid"])
    assert.throws(()=>readStep(occt,Buffer.from(value)),/文件头/);
  assert.throws(()=>readStep(occt,Buffer.from("ISO-10303-21;")),/截断/);
  assert.throws(()=>compactModel({success:true,meshes:[]}),/实体/);
  const broken={attributes:{position:{array:[0,0,NaN]}},index:{array:[0,1,2]}};
  assert.throws(()=>compactModel({success:true,meshes:[broken]}),/坐标/);
});

test("单一实体手测，换算和清单边界",async()=>{
  const m=step.analyze([(await four).meshes[0]]);
  assert.ok(m.manual && !m.geometry);
  assert.equal(step.convert("diameter",152),76);
  assert.equal(step.convert("diagonal",700),350);
  assert.equal(step.convert("adjacent",500),500/Math.SQRT2);
  const g={wheel_distance_mm:350,wheel_radius_mm:76};
  for (const k of Object.keys(g)) {
    for (const n of [spec[k].min,spec[k].max])
      assert.ok(step.checkGeometry({...g,[k]:n},spec).result);
    for (const n of [spec[k].min-0.01,spec[k].max+0.01,NaN,Infinity])
      assert.ok(step.checkGeometry({...g,[k]:n},spec).error);
  }
});
