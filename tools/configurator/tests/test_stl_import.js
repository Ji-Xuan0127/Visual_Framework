"use strict";

const assert=require("node:assert/strict");
const test=require("node:test");
const stl=require("../static/stl_import.js");
const spec=require("../manifest.json").deployment.chassis;

// 四轮轴线沿底盘半径，包含任意偏航角，坐标原点不在车架中心。
function wheel(x,y,r=76,angle=Math.atan2(y,x),z=r) {
  const faces=[], c=Math.cos(angle),s=Math.sin(angle);
  const p=(u,v,h)=>[x+u*c-v*s,y+u*s+v*c,z+h];
  const ring=(u,i)=>p(u,r*Math.cos(Math.PI*i/32),r*Math.sin(Math.PI*i/32));
  for (let i=0;i<64;i++) {
    const a=ring(-18,i),b=ring(18,i),d=ring(-18,i+1),e=ring(18,i+1);
    faces.push([a,b,d],[b,e,d],[p(-18,0,0),a,d],[p(18,0,0),e,b]);
  }
  return faces;
}

function box(x,y,z,w,d,h) {
  const v=Array.from({length:8},(_,i)=>[x+(i&1)*w,y+((i>>1)&1)*d,z+(i>>2)*h]);
  return [[0,1,3,2],[4,5,7,6],[0,1,5,4],[2,3,7,6],[0,2,6,4],[1,3,7,5]]
    .flatMap(([a,b,c,d])=>[[v[a],v[b],v[c]],[v[a],v[c],v[d]]]);
}

function assembly(y=250) {
  return [...box(-160,-130,100,320,260,20),
    ...[-250,250].flatMap(x=>[...wheel(x,y),...wheel(x,-y)])]
    .map(tri=>tri.map(([x,y,z])=>[x+143,y-112,z+52]));
}

function binary(faces,header="DM02") {
  const b=Buffer.alloc(84+50*faces.length);
  b.write(header);
  b.writeUInt32LE(faces.length,80);
  faces.forEach((tri,i)=>tri.flat().forEach((v,j)=>b.writeFloatLE(v,96+i*50+j*4)));
  return b;
}

function ascii(faces) {
  return Buffer.from("solid 底盘\r\n"+faces.map(tri=>"facet normal 0 0 1\n outer loop\n"+
    tri.map(v=>" vertex "+v.join(" ")).join("\n")+"\n endloop\nendfacet\n").join("")+"endsolid 底盘\n");
}

function measure(buffer,format="Binary",unit="mm",up="Z") {
  const parsed=stl.parseSTL(buffer);
  assert.equal(parsed.format,format);
  return stl.analyze(stl.splitMeshes(parsed),unit,up);
}

function square(model) {
  assert.equal(model.selected.length,4);
  const g=model.geometry;
  assert.ok(Math.abs(g.wheel_distance_mm/(250*Math.SQRT2)-1)<0.01);
  assert.ok(Math.abs(g.wheel_radius_mm/76-1)<0.01);
  assert.ok(!g.nonSquare && !g.lowConfidence && g.deviation<0.01);
  assert.ok(stl.checkGeometry(g,spec).result);
}

test("二进制、solid 文件头、ASCII、带偏移量的视图",()=>{
  const faces=assembly();
  square(measure(binary(faces).buffer));
  square(measure(binary(faces,"solid this is binary")));
  square(measure(ascii(faces),"ASCII"));
  const data=Buffer.concat([Buffer.alloc(13),binary(faces)]);
  square(measure(data.subarray(13)));
});

test("米制 Y-up、英寸 X-up 和重新分析同一模型",()=>{
  const meters=assembly().map(tri=>tri.map(([x,y,z])=>[y/1000,z/1000,x/1000]));
  const meshes=stl.splitMeshes(stl.parseSTL(binary(meters)));
  assert.ok(stl.analyze(meshes).box.span<5);
  square(stl.analyze(meshes,"m","Y"));
  const inches=assembly().map(tri=>tri.map(([x,y,z])=>[z/25.4,x/25.4,y/25.4]));
  square(measure(ascii(inches),"ASCII","inch","X"));
});

test("排除上装、悬空同形轮与微小碎片",()=>{
  const model=measure(binary([...assembly(),...box(0,0,350,140,140,140),
    ...wheel(0,0,76,0,550),...box(50,50,-100,0.01,0.01,0.01)]));
  assert.equal(model.parts.length,7);
  square(model);
});

test("非正方形的等距轮心也报警",()=>{
  const g=measure(binary(assembly(120))).geometry;
  assert.ok(g.deviation<0.01 && g.nonSquare);
  assert.equal(g.ratios.length,4);
});

test("三轮全向按等边三角形测量，不能把三个轮子当作四轮结果",()=>{
  const faces=[...box(-90,-90,120,180,180,15),...wheel(0,-250),
    ...wheel(125*Math.sqrt(3),125),...wheel(-125*Math.sqrt(3),125)];
  for (const data of [binary(faces),ascii(faces)]) {
    const meshes=stl.splitMeshes(stl.parseSTL(data));
    const {selected,geometry:g}=stl.analyze(meshes,"mm","Z",3);
    assert.equal(selected.length,3);
    assert.ok(Math.abs(g.wheel_distance_mm-250)<0.01 && Math.abs(g.wheel_radius_mm-76)<0.01);
    assert.ok(g.error<0.001 && !g.lowConfidence);
    assert.equal(stl.geometry(selected),null);
    assert.equal(stl.analyze(meshes).geometry,null);
  }
  assert.equal(stl.convert("triangle",500),500/Math.sqrt(3));
});

test("单一连通体手测，换算和清单边界",()=>{
  const m=measure(binary(box(0,0,0,500,500,80)));
  assert.ok(m.manual && !m.geometry);
  assert.equal(stl.convert("diameter",152),76);
  assert.equal(stl.convert("diagonal",700),350);
  assert.equal(stl.convert("adjacent",500),500/Math.SQRT2);
  const g={wheel_distance_mm:350,wheel_radius_mm:76};
  for (const k of Object.keys(g)) {
    for (const n of [spec[k].min,spec[k].max])
      assert.ok(stl.checkGeometry({...g,[k]:n},spec).result);
    for (const n of [spec[k].min-0.01,spec[k].max+0.01,NaN,Infinity])
      assert.ok(stl.checkGeometry({...g,[k]:n},spec).error);
  }
});

test("损坏或超限 STL 明确拒绝",()=>{
  const b=binary(assembly(),"solid test");
  assert.throws(()=>stl.parseSTL(Buffer.alloc(0)),/空/);
  assert.throws(()=>stl.parseSTL(b.subarray(0,-1)),/截断/);
  assert.throws(()=>stl.parseSTL(binary([])),/数量/);
  assert.throws(()=>stl.parseSTL(ascii([])),/三角面/);
  assert.throws(()=>stl.parseSTL(ascii(assembly()).subarray(0,-20)),/截断/);
  for (const n of [NaN,Infinity,-Infinity]) {
    b.writeFloatLE(n,96);
    assert.throws(()=>stl.parseSTL(b),/顶点/);
    assert.throws(()=>stl.parseSTL(ascii([[[n,0,0],[1,0,0],[0,1,0]]])),/顶点/);
  }
  b.writeUInt32LE(0xffffffff,80);
  assert.throws(()=>stl.parseSTL(b),/数量/);
  const huge=Buffer.alloc(84+50*100001);
  huge.writeUInt32LE(100001,80);
  assert.throws(()=>stl.parseSTL(huge),/简化/);
});
