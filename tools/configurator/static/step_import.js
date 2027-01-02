/* STEP 实体已由后台线程转换到毫米坐标。纯几何函数与 Node 测试共用。 */
(function () {
"use strict";

const MAX_BYTES=128*1024*1024;
const axisOrder={Z:[0,1,2],Y:[2,0,1],X:[1,2,0]};
const mean=a=>a.reduce((x,y)=>x+y,0)/a.length;
const length=(a,b)=>Math.hypot(a.cx-b.cx,a.cy-b.cy);
const convert=(kind,mm)=>mm/(kind==="triangle"?Math.sqrt(3):kind==="adjacent"?Math.SQRT2:2);

function bounds(points) {
  const lo=[Infinity,Infinity,Infinity], hi=[-Infinity,-Infinity,-Infinity];
  for (const p of points) for (let k=0;k<3;k++) {
    lo[k]=Math.min(lo[k],p[k]);
    hi[k]=Math.max(hi[k],p[k]);
  }
  const size=hi.map((v,k)=>v-lo[k]);
  return {lo,hi,size,span:Math.max(...size)};
}

// 在轮面局部坐标中最小二乘拟圆。先去均值，避免装配原点离车轮很远时损失精度。
function circleFit(samples) {
  const u=mean(samples.map(p=>p.u)), z=mean(samples.map(p=>p.z));
  let xx=0,xy=0,yy=0,xr=0,yr=0;
  for (const p of samples) {
    const x=p.u-u, y=p.z-z, r2=x*x+y*y;
    xx+=x*x; xy+=x*y; yy+=y*y; xr+=x*r2; yr+=y*r2;
  }
  const det=xx*yy-xy*xy;
  if (det<=1e-4*(xx+yy)**2) return null;
  const cu=u+(xr*yy-yr*xy)/(2*det), cz=z+(yr*xx-xr*xy)/(2*det);
  const radii=samples.map(p=>Math.hypot(p.u-cu,p.z-cz));
  return {u:cu,z:cz,radius:mean(radii),radii};
}

// 每隔 5° 找一次轮面与地面的接触点，避免把密集的内孔、轮辐顶点计入外径。
// 多排滚子可能有不同的接触半径。保留拟合残差供界面提示，不强制贴合预设。
function fitRim(profile,height) {
  let ring=[];
  for (let i=0;i<72;i++) {
    const c=Math.cos(i*Math.PI/36), s=Math.sin(i*Math.PI/36);
    let best=-Infinity, hit;
    for (const p of profile) {
      const d=p.u*c+p.z*s;
      if (d>best) { best=d; hit=p; }
    }
    ring.push({u:hit.u,z:hit.z,hit,c,s});
  }
  if (new Set(ring.map(p=>p.hit)).size<8) return null;
  // 剔除局部缺口和孤立尖点，要求剩余接触点仍覆盖大部分圆周。
  for (let pass=0;pass<4;pass++) {
    const fit=circleFit(ring);
    if (!fit || Math.hypot(fit.u,fit.z)>height*0.1 || Math.abs(2*fit.radius-height)>height*0.15)
      return null;
    const errors=fit.radii.map(r=>Math.abs(r-fit.radius));
    const median=errors.slice().sort((a,b)=>a-b)[Math.floor(errors.length/2)];
    const keep=ring.filter((p,i)=>errors[i]<=Math.max(height*0.002,median*3));
    if (keep.length===ring.length || pass===3) {
      if (median>height*0.01) return null;
      // 圆柱用拟合半径，避免三角面弦高误差。滚子外缘不等高时，接地点可能
      // 偏离竖直方向，应当取轮心到支撑平面的法向距离，而非轮心到接触点的斜距。
      const spread=Math.max(...fit.radii)-Math.min(...fit.radii);
      const rolling=spread>height*0.0005;
      const radius=rolling?mean(ring.map(p=>(p.u-fit.u)*p.c+(p.z-fit.z)*p.s)):fit.radius;
      return {u:fit.u,z:fit.z,radius,spread,rolling};
    }
    if (keep.length<54 || new Set(keep.map(p=>p.hit)).size<8) return null;
    ring=keep;
  }
}

// 沿轮轴寻找成对的平行轮片。多对轮片共同支持的中面比含螺钉、凸台的外包盒可靠。
function axleCenter(profile,fit,height) {
  const rim=[], planes=[], tol=height*1e-5;
  for (const p of profile) {
    const r=Math.hypot(p.u-fit.u,p.z-fit.z);
    if (r>=fit.radius*0.9 && r<=fit.radius*1.03) rim.push(p.a);
    if (r>=fit.radius*0.5) planes.push(p.a);
  }
  if (!rim.length) return 0;
  const low=Math.min(...rim),high=Math.max(...rim),mid=(low+high)/2;
  planes.sort((a,b)=>a-b);
  const layers=[];
  for (let i=0,j;i<planes.length;i=j) {
    j=i+1;
    while (j<planes.length && planes[j]-planes[i]<=tol) j++;
    if (j-i>=6) layers.push({a:mean(planes.slice(i,j)),n:j-i});
  }
  const strong=layers.sort((a,b)=>b.n-a.n).slice(0,16);
  const pairs=[];
  for (const left of strong) for (const right of strong) {
    if (left.a>=mid || right.a<=mid) continue;
    const center=(left.a+right.a)/2;
    if (Math.abs(center-mid)<(high-low)*0.1)
      pairs.push({center,weight:Math.min(left.n,right.n)});
  }
  let best=0,result=mid;
  for (const p of pairs) {
    const group=pairs.filter(q=>Math.abs(q.center-p.center)<tol*2);
    const weight=group.reduce((sum,q)=>sum+q.weight,0);
    if (group.length>=2 && weight>best) {
      best=weight;
      result=mean(group.map(q=>q.center));
    }
  }
  return result;
}

// 轮轴应水平。先粗搜俯视最窄方向，再只对可能是车轮的零件逐级细化角度。
function fitWheel(points,id) {
  const box=bounds(points), [x,y,z]=box.lo, height=box.size[2];
  let best=Infinity, angle=0;
  function scan(center,step,n) {
    for (let j=-n;j<=n;j++) {
      const a=center+j*step, c=Math.cos(a), s=Math.sin(a);
      let min=Infinity,max=-Infinity;
      for (const p of points) {
        const u=(p[0]-x)*c+(p[1]-y)*s;
        min=Math.min(min,u);
        max=Math.max(max,u);
      }
      if (max-min<best) {best=max-min;angle=a;}
    }
  }
  scan(0,Math.PI/36,18);
  scan(angle,Math.PI/360,5);
  const candidate=height>0 && best<height*1.15 && points.length>=16 &&
    Math.hypot(box.size[0],box.size[1])>=height*0.75;
  if (candidate) for (let i=1;i<=4;i++) scan(angle,Math.PI/(360*10**i),5);
  const c=Math.cos(angle), s=Math.sin(angle);
  let cx=x+box.size[0]/2, cy=y+box.size[1]/2, cz=z+height/2;
  const profile=candidate?points.map(p=>({a:(p[0]-cx)*c+(p[1]-cy)*s,
    u:(p[1]-cy)*c-(p[0]-cx)*s,z:p[2]-cz})):[];
  const fit=candidate?fitRim(profile,height):null;
  if (fit) {
    const a=axleCenter(profile,fit,height);
    cx+=a*c-fit.u*s;
    cy+=a*s+fit.u*c;
    cz+=fit.z;
  }
  let extent=0;
  const radii=[];
  for (const p of points) {
    const u=(p[1]-cy)*c-(p[0]-cx)*s;
    extent=Math.max(extent,Math.abs(u));
    if (!fit) radii.push(Math.hypot(u,p[2]-cz));
  }
  const radius=fit?.radius??radii.sort((a,b)=>a-b)[Math.floor((radii.length-1)*0.98)];
  const shape=height?Math.abs(2*extent/height-1)+Math.abs(2*radius/height-1):Infinity;
  return {id,points,box,cx,cy,cz,radius,width:best,height,shape,rimSpread:fit?.spread,rolling:fit?.rolling};
}

function geometry(wheels,count=4) {
  if (wheels.length!==count) return null;
  const cx=mean(wheels.map(p=>p.cx)), cy=mean(wheels.map(p=>p.cy));
  const ordered=wheels.slice().sort((a,b)=>Math.atan2(a.cy-cy,a.cx-cx)-Math.atan2(b.cy-cy,b.cx-cx));
  const distances=ordered.map(p=>length(p,{cx,cy})), distance=mean(distances);
  const deviation=Math.max(...distances.map(v=>Math.abs(v-distance)));
  const sides=ordered.map((p,i)=>length(p,ordered[(i+1)%count]));
  const diagonals=count===3?[]:[length(ordered[0],ordered[2]),length(ordered[1],ordered[3])];
  const diagonal=count===3?distance:mean(diagonals);
  // 长方形到质心也等距，须逐边检查，不能只用平均边长或等半径判别。
  const ratios=sides.map(side=>side/diagonal);
  const ideal=count===3?Math.sqrt(3):Math.SQRT1_2;
  const error=diagonal?Math.max(deviation/distance,...ratios.map(v=>Math.abs(v/ideal-1)),
    ...diagonals.map(v=>Math.abs(v/diagonal-1))):Infinity;
  const radius=mean(wheels.map(p=>p.radius));
  const spread=Math.max(...wheels.map(p=>Math.abs(p.radius-radius)/radius));
  return {cx,cy,ordered,distances,deviation,ratios,error,nonSquare:count===4 && error>0.05,
    lowConfidence:spread>0.08 || wheels.some(p=>p.shape>0.2 || p.width>p.height*0.9),
    wheel_radius_mm:radius,wheel_distance_mm:distance};
}

function detectWheels(parts,box,count=4) {
  const candidates=parts.filter(p=>p.height>0 && p.shape<0.55 && p.width<p.height*1.15 &&
    p.box.lo[2]-box.lo[2]<p.height*0.35).map(p=>({
      p,score:p.shape+(p.box.lo[2]-box.lo[2])/p.height+0.025*box.span/p.height
    })).sort((a,b)=>a.score-b.score).slice(0,18);
  // 限制组合数，避免螺钉、辊子等大量小件导致组合爆炸。
  let best=Infinity, selected=[];
  function search(start,group) {
    if (group.length<count) {
      for (let i=start;i<=candidates.length-(count-group.length);i++)
        search(i+1,[...group,candidates[i]]);
      return;
    }
    const wheels=group.map(v=>v.p);
    const spread=key=>{
      const values=wheels.map(p=>p[key]);
      return (Math.max(...values)-Math.min(...values))/Math.max(...values);
    };
    if (spread("radius")>0.25 || spread("width")>0.5) return;
    const g=geometry(wheels,count);
    if (g.wheel_distance_mm<=g.wheel_radius_mm || !Number.isFinite(g.error)) return;
    const score=mean(group.map(v=>v.score))+spread("radius")+g.error+g.deviation/g.wheel_distance_mm;
    if (score<best) {best=score;selected=wheels;}
  }
  if (count===3 || count===4) search(0,[]);
  return selected;
}

function analyze(meshes,up="Z",count=4) {
  const axes=axisOrder[up];
  const parts=meshes.map((mesh,i)=>fitWheel(mesh.map(p=>axes.map(k=>p[k])),i));
  const box=bounds(parts.flatMap(p=>[p.box.lo,p.box.hi]));
  const selected=detectWheels(parts,box,count);
  return {parts,box,selected,manual:parts.length<count,geometry:geometry(selected,count)};
}

function checkGeometry(g,spec) {
  const result={};
  for (const key of ["wheel_distance_mm","wheel_radius_mm"]) {
    const f=spec[key], value=g[key];
    if (!Number.isFinite(value) || value<f.min || value>f.max)
      return {error:f.label+" 须在 "+f.min+" 至 "+f.max+" 之间。"};
    result[key]=Number(value.toFixed(6));
  }
  return {result};
}

// 标称值只是额外的确认选项。仅在原车四轮布局且每轮两项尺寸都相差不超过
// 0.25 mm 时提供，始终保留模型测量值，不把其他底盘自动修正到原车尺寸。
function nominalGeometry(g,spec) {
  if (!g || g.ordered.length!==4 || g.nonSquare || g.lowConfidence) return null;
  const L=spec.wheel_distance_mm.default, r=spec.wheel_radius_mm.default;
  if (!g.ordered.every((p,i)=>p.rimSpread!==undefined &&
      Math.abs(g.distances[i]-L)<=0.25 && Math.abs(p.radius-r)<=0.25)) return null;
  return checkGeometry({wheel_distance_mm:L,wheel_radius_mm:r},spec).result;
}

const fmt=n=>Number(n.toFixed(3));
function projection(canvas,box,horizontal,axis) {
  const w=canvas.width,h=canvas.height;
  const scale=Math.min((w-88)/box.size[horizontal],(h-88)/box.size[axis]);
  const zoom=Number.isFinite(scale)?scale:1;
  const x=box.lo[horizontal]+box.size[horizontal]/2, y=box.lo[axis]+box.size[axis]/2;
  return {
    zoom, point:(a,b)=>[w/2+(a-x)*zoom,h/2-(b-y)*zoom],
    click:e=>{
      const rect=canvas.getBoundingClientRect();
      return [(e.clientX-rect.left)*w/rect.width,(e.clientY-rect.top)*h/rect.height];
    }
  };
}

function draw(canvas,model,selected,g,axis,marks,manual,front) {
  const ctx=canvas.getContext("2d"), {box,parts}=model;
  const top=axis===1, horizontal=!top && front?1:0;
  const view=projection(canvas,box,horizontal,axis), {point,zoom}=view;
  const project=v=>point(v[horizontal],v[axis]);
  ctx.clearRect(0,0,canvas.width,canvas.height);
  function line(points,color,closed=false) {
    ctx.strokeStyle=color;
    ctx.lineWidth=3;
    ctx.beginPath();
    for (const p of points) ctx.lineTo(...p);
    if (closed) ctx.closePath();
    ctx.stroke();
  }
  function circle([x,y],r,color,fill=false) {
    ctx.beginPath();
    ctx.arc(x,y,r,0,2*Math.PI);
    ctx.lineWidth=3;
    ctx.strokeStyle=ctx.fillStyle=color;
    if (fill) ctx.fill(); else ctx.stroke();
  }
  const center=p=>project([p.cx,p.cy,p.cz]);
  if (!top) line([project(box.lo),point(box.hi[horizontal],box.lo[2])],"#cc8224");
  // 用抽样三角边补足低面数模型的轮廓。选中件和标注最后绘制。
  ctx.strokeStyle=model.outlines.length<3000?"#738a9a8a":"#8296a340";
  ctx.lineWidth=1.3;
  ctx.beginPath();
  for (const tri of model.outlines) {
    ctx.moveTo(...project(tri[0]));
    ctx.lineTo(...project(tri[1]));
    ctx.lineTo(...project(tri[2]));
    ctx.closePath();
  }
  ctx.stroke();
  ctx.font="bold 24px sans-serif";
  for (const highlight of [false,true]) {
    ctx.fillStyle=highlight?"#007c69":"#62798a";
    const size=highlight?5:2;
    for (const p of parts) {
      if (highlight!==selected.has(p)) continue;
      const step=Math.ceil(p.points.length/10000);
      for (let i=0;i<p.points.length;i+=step) {
        const [x,y]=project(p.points[i]);
        ctx.fillRect(x-size/2,y-size/2,size,size);
      }
    }
  }
  if (top && g) {
    line(g.ordered.map(center),"#008b7966",true);
    const origin=point(g.cx,g.cy);
    for (const p of selected) line([origin,center(p)],"#008b79");
    circle(origin,8,"#cd6220",true);
  }
  for (const p of selected) {
    const pos=center(p);
    circle(pos,top?10:p.radius*zoom,"#007c69",top);
    // 前后轮可能重合，编号只标在俯视图上。
    if (top) {
      const label="#"+(p.id+1), width=ctx.measureText(label).width;
      const x=Math.min(canvas.width-width-6,pos[0]+14),y=pos[1]-12;
      ctx.fillStyle="white";
      ctx.fillRect(x-3,y-22,width+6,27);
      ctx.fillStyle="#006f63";
      ctx.fillText(label,x,y);
    }
  }
  if (manual && marks.length) {
    line(marks,"#ba401e");
    for (const mark of marks) circle(mark,7,"#ba401e",true);
  }
  return view;
}

function open(spec,speed,apply,chassis={}) {
  const triangle=chassis.layout==="omni3", count=triangle?3:4;
  const square=!triangle && (chassis.mount_angle_rad??Math.PI/4)===Math.PI/4;
  const $=id=>document.getElementById("step"+id);
  const dialog=$("Dialog"), file=$("File"), up=$("Up"), manual=$("Manual");
  const spacing=$("Spacing"), diameter=$("Diameter"), list=$("Parts");
  let parsed,model,selected,marks,values,nominal,worker;
  file.value="";
  up.value="Z";
  $("Front").checked=false;
  $("Kind").innerHTML=triangle?'<option value="triangle">等边三角形边长</option>':
    '<option value="diagonal">对角轮心距</option>'+(square?'<option value="adjacent">相邻轮心距</option>':"");
  $("Workspace").hidden=true;
  $("Error").textContent="";
  $("Apply").disabled=true;
  $("Nominal").hidden=true;

  function refresh() {
    const warnings=[], g=manual.checked?null:geometry([...selected],count);
    if (model.box.span<5) warnings.push("整体跨度小于 5 mm，请检查 CAD 导出单位。");
    if (manual.checked) {
      warnings.push(model.parts.length===1?"模型只有一个实体，请量测轮心距和外径。":"手动量测无法校验对称性，请核对轮位和安装角。");
    } else if (!g) {
      warnings.push("请选择 "+count+" 个轮子。若轮子与车架相连或辊子分散，请改用手动量测。");
    } else {
      if (triangle && g.error>0.05) warnings.push("轮心明显偏离等边三角形，请复核布局。");
      if (square && g.nonSquare) warnings.push("轮心明显偏离正方形，请核对轮 1 滚动角。回填不会更改安装角。");
      if (!triangle && !square) warnings.push("仅回填平均力臂与半径，请核对矩形轮距、轴距和当前滚动角。");
      if (g.ordered.some(p=>p.rimSpread===undefined))
        warnings.push("部分轮缘无法稳定拟圆，已按径向距离的 98% 分位估算，请复核。");
      else if (g.ordered.some(p=>p.rolling))
        warnings.push("轮缘不等高，显示的是平均滚动半径。各轮中最大的轮缘半径差为 "+
          fmt(Math.max(...g.ordered.map(p=>p.rimSpread)))+" mm。");
      if (g.lowConfidence) warnings.push("轮廓或尺寸差异较大，识别置信度低，请重新选择零件或手动量测。");
    }
    $("Warning").textContent=warnings.join(" ");
    const measurement=manual.checked?{
      wheel_distance_mm:convert($("Kind").value,spacing.valueAsNumber),
      wheel_radius_mm:convert("diameter",diameter.valueAsNumber)
    }:g;
    const check=measurement?checkGeometry(measurement,spec):{};
    values=check.result;
    $("Apply").disabled=!values;
    nominal=square && values?nominalGeometry(g,spec):null;
    $("Nominal").hidden=!nominal;
    if (nominal) $("Nominal").textContent="按原车标称回填 L "+nominal.wheel_distance_mm+
      " / r "+nominal.wheel_radius_mm+" mm";
    $("Apply").textContent=nominal?"按测量值回填":"确认回填";
    $("Range").textContent=check.error || "";
    const d=measurement?.wheel_distance_mm,r=measurement?.wheel_radius_mm;
    const show=v=>Number.isFinite(v)?fmt(v):"—";
    $("Values").textContent="轮心到中心 L　"+show(d)+" mm　·　轮半径 r　"+show(r)+" mm";
    $("Symmetry").textContent=g?"最大偏差 "+fmt(g.deviation)+" mm　·　"+(triangle?"边长 / 力臂 ":"边长 / 平均对角线 ")+
      (g.ratios.every(Number.isFinite)?g.ratios.map(fmt).join(" / "):"无效")+(triangle?"（理想 1.732）":"（理想 0.707）"):"对称度未测";
    const limit=spec.wheel_max_rad_s;
    $("Speed").textContent="";
    if (!Number.isFinite(speed) || speed<limit.min || speed>limit.max) {
      $("Speed").textContent="轮速上限无效，无法估算理论速度。";
    } else if (values) {
      // 与新版轮位预览共用投影矩阵，三轮和非 π/4 布局的 X、Y 上限可不同。
      try {
        const rows=ChassisGeometry.wheelRows({...chassis,...values});
        const max=j=>fmt(speed*r/Math.max(...rows.map(row=>Math.abs(row[j])))/(j===2?1:1000));
        $("Speed").textContent="按 "+speed+" rad/s 估算 X / Y 平移 "+max(0)+" / "+max(1)+
          " m/s，原地旋转 "+max(2)+" rad/s。未计其他限幅，不覆盖速度设置。";
      } catch (err) { $("Speed").textContent="请复核安装角，无法估算理论速度。"; }
    }
  }

  function redraw() {
    const active=manual.checked?new Set():selected, g=geometry([...active],count);
    $("TopHint").textContent=manual.checked?"俯视 · 依次点击两个轮心":"俯视 · 点击零件选轮，绿色为已选";
    $("SideHint").textContent=($("Front").checked?"主视":"侧视")+
      (manual.checked?" · 沿轮径取两点，橙线为底面":" · 绿色为估算外径，橙线为底面");
    $("Measure").hidden=!manual.checked;
    $("Select").hidden=manual.checked;
    $("Count").textContent="已选 "+selected.size+" / "+count;
    for (const input of list.querySelectorAll("input"))
      input.checked=selected.has(model.parts[Number(input.value)]);
    for (const axis of [1,2]) {
      const canvas=$(axis===1?"Top":"Side");
      const view=draw(canvas,model,active,g,axis,marks[axis],manual.checked,$("Front").checked);
      canvas.onclick=e=>{
        const pos=view.click(e);
        if (!manual.checked) {
          if (axis!==1) return;
          // 候选点与轮心都可以点击。重叠零件可通过列表精确选择。
          let hit, best=26;
          for (const p of model.parts) {
            const test=(x,y)=>{
              const [u,v]=view.point(x,y), delta=Math.hypot(u-pos[0],v-pos[1]);
              if (delta<best) {best=delta;hit=p;}
            };
            test(p.cx,p.cy);
            for (const v of p.points) test(v[0],v[1]);
          }
          if (hit) toggle(hit);
          return;
        }
        const pair=marks[axis];
        if (pair.length===2) pair.length=0;
        pair.push(pos);
        const field=axis===1?spacing:diameter;
        field.value=pair.length===2?fmt(Math.hypot(pos[0]-pair[0][0],pos[1]-pair[0][1])/view.zoom):"";
        redraw();
      };
    }
    refresh();
  }

  function toggle(p) {
    if (selected.has(p)) selected.delete(p);
    else selected.add(p);
    redraw();
  }
  // 分页列出复杂装配，避免为上千个连接件同时创建控件。
  function populate() {
    list.replaceChildren();
    let index=0;
    function more() {
      const end=Math.min(index+100,model.parts.length);
      for (;index<end;index++) {
        const p=model.parts[index], label=document.createElement("label"), input=document.createElement("input");
        input.type="checkbox";
        input.value=p.id;
        input.checked=selected.has(p);
        input.onchange=()=>toggle(p);
        label.append(input,"#"+(p.id+1)+" "+parsed.names[p.id]+"　Ø "+fmt(2*p.radius)+" · 高 "+fmt(p.cz));
        list.append(label);
      }
      if (index<model.parts.length) {
        const button=document.createElement("button");
        button.textContent="更多零件";
        button.onclick=()=>{button.remove();more();};
        list.append(button);
      }
    }
    more();
  }
  function rebuild() {
    if (!parsed) return;
    model=analyze(parsed.meshes,up.value,count);
    model.outlines=[];
    const axes=axisOrder[up.value], coords=parsed.outlines;
    for (let i=0;i<coords.length;i+=9) {
      model.outlines.push([0,3,6].map(offset=>axes.map(k=>coords[i+offset+k])));
    }
    selected=new Set(model.selected);
    marks={1:[],2:[]};
    spacing.value=diameter.value="";
    manual.checked=model.manual;
    manual.disabled=model.parts.length===1;
    $("Info").textContent="STEP · "+parsed.count+" 个三角面 · "+model.parts.length+" 件 · 整体 "+
      model.box.size.map(fmt).join(" × ")+" mm";
    $("Workspace").hidden=false;
    populate();
    redraw();
  }
  up.onchange=rebuild;
  $("Front").onchange=()=>{marks[2]=[];redraw();};
  manual.onchange=redraw;
  $("Kind").onchange=refresh;
  $("Reset").onclick=()=>{selected=new Set(model.selected);redraw();};
  spacing.oninput=()=>{marks[1]=[];redraw();};
  diameter.oninput=()=>{marks[2]=[];redraw();};
  function stopWorker() {
    worker?.terminate();
    worker=null;
  }
  file.onchange=()=>{
    stopWorker();
    const source=file.files[0];
    parsed=model=values=nominal=selected=null;
    $("Top").onclick=$("Side").onclick=null;
    list.replaceChildren();
    $("Workspace").hidden=true;
    $("Apply").disabled=true;
    $("Nominal").hidden=true;
    $("Error").textContent="";
    if (!source) return;
    const fail=message=>{
      stopWorker();
      $("Error").textContent="无法读取 STEP。"+message;
    };
    if (!/\.ste?p$/i.test(source.name)) return fail("请选择 .step 或 .stp 文件。");
    if (!source.size) return fail("文件为空。");
    if (source.size>MAX_BYTES) return fail("模型超过 128 MiB，请简化装配或仅导出底板与车轮。");
    $("Error").textContent="正在加载 STEP 解析器…";
    try {
      // 本地和 Pages 按需加载同源脚本，单文件版从内嵌内容创建后台线程。
      const inline=document.getElementById("stepWorkerSource");
      const url=inline?URL.createObjectURL(new Blob([inline.textContent],{type:"text/javascript"})):null;
      try { worker=new Worker(url || "step_worker.js"); }
      finally { if (url) URL.revokeObjectURL(url); }
      const current=worker;
      worker.onerror=()=>{
        if (worker===current) fail("解析器加载或运行失败，请检查浏览器支持与可用内存。");
      };
      worker.onmessage=({data})=>{
        if (worker!==current || !dialog.open) return;
        if (data.status) { $("Error").textContent=data.status; return; }
        if (data.error) return fail(data.error);
        stopWorker();
        parsed=data;
        $("Error").textContent="";
        rebuild();
      };
      worker.postMessage(source);
    } catch (err) { fail(err.message); }
  };
  function confirmGeometry(result) {
    if (!result || !dialog.open) return;
    dialog.close();
    apply(result);
  }
  $("Apply").onclick=()=>confirmGeometry(values);
  $("Nominal").onclick=()=>confirmGeometry(nominal);
  dialog.onclose=()=>{
    stopWorker();
    parsed=model=selected=null;
    $("Top").onclick=$("Side").onclick=null;
    list.replaceChildren();
    file.value="";
  };
  dialog.showModal();
}

const api={analyze,fitWheel,detectWheels,geometry,convert,checkGeometry,nominalGeometry,open};
if (typeof module!=="undefined" && module.exports) module.exports=api;
else window.StepImport=api;
})();
