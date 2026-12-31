/* 本地页面与 Pages 共用。默认值、单位、取值范围均来自同一份 manifest。 */
"use strict";

function setupDefaults(key) {
  return Object.fromEntries(Object.entries(manifest.deployment[key]).map(([k,f])=>[k,f.default]));
}

function setupField(key,k,settings=cfg[key]) {
  const f=manifest.deployment[key][k] ?? manifest.deployment.layouts[settings.layout||"omni4"].fields[k];
  const value=k in settings?settings[k]:f.default;
  const attr=`data-section="${key}" data-param="${k}"`;
  if (f.type==="boolean") return `<label class="switch">
    <input type="checkbox" ${attr} ${value?"checked":""}>${esc(f.label)}</label>`;
  const [name,unit]=f.label.split(" · ");
  let control;
  const isList=f.type==="channel" || f.type==="direction";
  if (isList) {
    const sw=k==="swa_dir";
    const options=f.type==="channel" ? Array.from({length:16},(_,i)=>[i+1,"CH"+(i+1)]) :
      [[1,sw?"高档":"+1 正向"],[-1,sw?"低档":"−1 反向"]];
    control=`<select ${attr}>${options.map(([n,t])=>
      `<option value="${n}" ${n===value?"selected":""}>${t}</option>`).join("")}</select>`;
  } else {
    control=`<span class="number-box"><input type="number" required ${attr} min="${f.min}" max="${f.max}"
      step="${f.type==="integer"?1:"any"}" value="${esc(value)}">${unit?`<span>${esc(unit)}</span>`:""}</span>`;
  }
  return `<label class="field"><span>${esc(isList?f.label:name)}</span>${control}</label>`;
}

function layoutKey(c) {
  if (!c || c.profile==="default") return "default";
  if (c.layout==="custom") return "custom"+c.wheels.length;
  return c.layout || "omni4";
}

function layoutOptions(includeDefault=true) {
  const spec=manifest.deployment.layouts;
  const keys=["omni4","mecanum4","omni3"];
  const presets=keys.map(k=>[k,spec[k].label]);
  if (includeDefault) presets.unshift(["default","原车四轮全向 · π/4"]);
  for (const n of [4,3]) presets.push(["custom"+n,spec.custom.label+" · "+n+" 轮"]);
  return presets.map(([k,label])=>`<option value="${k}">${esc(label)}</option>`).join("");
}

function wheelCount(key) {
  return key==="default"?4:key.startsWith("custom")?Number(key.slice(-1)):manifest.deployment.layouts[key].count;
}

// 切换布局时保留已有轴、方向、遥控、限幅和 PID。只有新建原车允许锁定原车模式。
function layoutConfig(previous, key, bindings) {
  const c=setupDefaults("chassis");
  if (previous) for (const k of Object.keys(c)) c[k]=previous[k];
  c.wheels=bindings.map(({axis,direction})=>({axis,direction}));
  if (key==="default") return c;
  c.profile="custom";
  c.layout=key.startsWith("custom")?"custom":key;
  // 切到不使用公共力臂的布局后，不能被旧的空输入挡住生成。
  const distance=manifest.deployment.chassis.wheel_distance_mm;
  if (["custom","mecanum4"].includes(c.layout) &&
      !(c.wheel_distance_mm>=distance.min && c.wheel_distance_mm<=distance.max))
    c.wheel_distance_mm=distance.default;
  for (const [name,field] of Object.entries(manifest.deployment.layouts[c.layout].fields))
    c[name]=previous?.layout===c.layout ? previous[name] : field.default;
  if (c.layout==="custom") {
    const source=previous?.wheels.length===bindings.length ? previous :
      {...c,layout:bindings.length===3?"omni3":"omni4"};
    const poses=ChassisGeometry.placements(source);
    c.wheels.forEach((wheel,i)=>{
      const saved=previous?.layout==="custom" && previous.wheels[i];
      for (const k of Object.keys(manifest.deployment.wheel_geometry)) {
        let v=(saved||poses[i])[k];
        if (v===undefined) continue;
        if (!saved && k.endsWith("_mm")) v=Number(v.toFixed(6));
        if (!saved && k==="angle_rad" && v>2*Math.PI) v-=2*Math.PI;
        wheel[k]=v;
      }
    });
  }
  return c;
}

function bindLayout(project,key,bindings) {
  project.chassis=layoutConfig(project.chassis,key,bindings);
  // 同样处理先关闭四轮底盘、再启用三轮的情况，避免隐藏的旧通道阻止生成。
  if (bindings.length===3 && project.usb_vofa)
    project.usb_vofa.channels=project.usb_vofa.channels.filter(k=>k!=="wheel_4");
}

function geometryInputs(wheel,i) {
  return '<div class="wheel-geometry">'+Object.entries(manifest.deployment.wheel_geometry).map(([key,f])=>
    `<label class="field"><span>${esc(f.label)}</span>
      <input type="number" step="any" min="${f.min}" max="${f.max}" data-wheel="${i}" data-prop="${key}"
        ${key==="radius_mm"?'placeholder="公共半径"':"required"} value="${esc(wheel[key]??"")}"></label>`
  ).join("")+"</div>";
}

function wheelSummary() {
  const c=cfg.chassis;
  if (!c) return;
  const limits=c.wheels.map(w=>cfg.motors.find(m=>m.name===w.axis)?.limit);
  const box=$("wheelSummary");
  $("wheelSketch").replaceChildren();
  $("zoomPlan").disabled=true;
  c.wheels.forEach((_,i)=>$("wheelSign"+i).textContent="");
  const geom=manifest.deployment.layouts[c.layout||"omni4"].fields;
  const valid=(v,f)=>Number.isFinite(v) && v>=f.min && v<=f.max;
  const complete=Object.entries(geom).every(([k,f])=>valid(k in c?c[k]:f.default,f)) &&
    (c.layout!=="custom" || c.wheels.every(w=>Object.entries(manifest.deployment.wheel_geometry)
      .every(([k,f])=>(k==="radius_mm" && w[k]===undefined) || valid(w[k],f))));
  if (!complete || ![c.wheel_max_rad_s,c.v_max_m_s,c.w_max_rad_s,c.wheel_radius_mm,c.wheel_distance_mm]
      .every(n=>Number.isFinite(n) && n>0)) {
    $("wheelSketch").textContent="请补全底盘参数";
    box.textContent="请填写有效的几何参数和速度上限。";
    return;
  }
  $("zoomPlan").disabled=false;
  $("wheelSketch").innerHTML=chassisDrawing(c);
  let rows;
  try { rows=ChassisGeometry.wheelRows(c); }
  catch(error) { box.textContent=error.message;return; }
  rows.forEach((r,i)=>{
    $("wheelSign"+i).textContent=r.map(n=>Math.abs(n)<1e-7?"0":n>0?"+":"−").join("");
  });
  if (!limits.every(n=>Number.isFinite(n) && n>0)) {
    box.textContent="完成轮位绑定后显示理论速度上限。";
    return;
  }
  const [x,y,w]=[c.v_max_m_s,c.v_max_m_s,c.w_max_rad_s].map((max,j)=>
    Math.min(max,...rows.map((r,i)=>{
      const radius=c.wheels[i].radius_mm??c.wheel_radius_mm;
      return r[j]===0?Infinity:radius*Math.min(c.wheel_max_rad_s,limits[i])/Math.abs(r[j])/(j===2?1:1000);
    })).toFixed(3));
  box.innerHTML=`<span>单轴上限</span><span>X <b>${x}</b> m/s</span><span>Y <b>${y}</b> m/s</span>`+
    (c.heading?`<span>旋转 <b>${w}</b> rad/s</span><small>混合指令等比限幅</small>`:"<small>当前仅平移</small>");
}

function drawLayoutBar(bar,selector,lockOriginal=false) {
  const names={default:"原车全向",omni4:"四轮全向",omni3:"三轮全向",mecanum4:"麦克纳姆",custom4:"独立四轮",custom3:"独立三轮"};
  bar.innerHTML=Array.from(selector.options,option=>{
    const {value,text}=option;
    option.disabled=value==="default" && lockOriginal;
    const hint=option.disabled?"原车参数固定，请在新建工程中选择原车预设":text;
    return `<button data-layout="${value}" title="${esc(hint)}" aria-pressed="${selector.value===value}" ${option.disabled?"disabled":""}>
      ${layoutThumbnail(value)}<span>${names[value]}</span>${icon(option.disabled?"lock":"tick")}</button>`;
  }).join("");
}

function renderDeployment() {
  renderVofa();
  const c=cfg.chassis, r=cfg.remote, original=c?.profile==="default";
  const selector=$("layoutSelect");
  const selected=c?layoutKey(c):selector.value||"default";
  selector.value=selected;
  drawLayoutBar($("layoutBar"),selector,!!c && !original);
  $("quickAdd").hidden=!!c?.wheels.some(w=>w.axis);
  $("enableChassis").checked=!!c;
  $("enableRemote").checked=!!r;
  $("enableRemote").disabled=!!c;
  $("navRadio").hidden=!r;
  const remote=$("remoteSetup");
  // 未启用时预览预设，不修改工程的模块、总线和电机。
  const shown=c||layoutConfig(null,selected,Array.from({length:wheelCount(selected)},()=>({})));
  renderDrive(shown,!c,original);
  if (r) {
    const fields=keys=>keys.map(k=>setupField("remote",k)).join("");
    remote.innerHTML=`<div class="panel">
      <div class="panel-title">${icon("remote")}<h3>摇杆映射</h3><span class="tag">UART5 · SBUS</span></div>
      <div class="section">
       <p class="guide">${c?"底盘已关联 FS-i6X，关闭底盘后可单独设置遥控器。":"仅启用遥控器时只映射通道。"}${original?"原车参数已锁定，请先在底盘页切换为自定义。":""}</p>
       ${["left_x","left_y","right_y"].map(k=>`<div class="fields setup-row">${fields([k,k+"_mid",k+"_dir"])}</div>`).join("")}
       <p class="hint">左杆控制平移，使用圆形死区。${original?"右 Y 目标航向由原车外环处理死区。":"右 Y 在死区内输出 0 rad，超出后按偏移量换算目标角度。"}</p>
      </div></div>
      <div class="panel"><div class="panel-title">${icon("sliders")}<h3>开关与校准</h3></div>
       <div class="section"><div class="fields">${fields(["swa","swa_dir","switch_mid","stick_range","angle_scale","dead_zone","timeout_ms"])}</div></div>
       <details class="section"><summary>仅保留读数的通道</summary>
        <p class="hint">不参与解锁或底盘控制。</p>
        <div class="fields">${fields(["right_x","swb","vra","vrb","swc","swd"])}</div></details>
      </div>`;
  } else {
    remote.innerHTML=`<div class="panel blank">${icon("remote")}<h3>FS-i6X 遥控器</h3>
      <p>通过 UART5 接收 SBUS 数据。启用后可设置摇杆通道、方向、死区及 SWA 使能档。</p>
      <button class="primary" data-enable="enableRemote">启用遥控器</button></div>`;
  }
  for (const node of remote.querySelectorAll("input,select")) node.disabled=!!original;
  for (const node of document.querySelectorAll('#remoteSetup input[type=number],#driveSetup .field input[type=number]'))
    showPrecision(node);
}

function renderDrive(c,preview,original) {
  const drive=$("driveSetup");
  const fields=keys=>keys.map(k=>setupField("chassis",k,c)).join("");
  const choices=cfg.motors.filter(m=>manifest.deployment.velocity_modes.includes(m.mode));
  const layout=c.layout||"omni4", spec=manifest.deployment.layouts[layout];
  const geometry=Object.keys(spec.fields);
  if (layout==="omni4" || layout==="omni3") geometry.unshift("wheel_distance_mm");
  const help={
    omni4:"轮序为右后、右前、左前、左后。轮 1 滚动角从 +X 逆时针量起，四轮沿圆周切线滚动。",
    omni3:"轮 1 的滚动正向从 +X 逆时针量起。轮 2、3 每次逆时针增加 2π/3，轮心沿圆周等间隔分布。",
    mecanum4:"轮序为左前、右前、右后、左后。滚子轴线俯视呈 X 型，滚动正向均朝前。轮距和轴距量到轮心。",
    custom:"从 +X 逆时针量滚动角。滚子偏角为投影方向相对滚动方向的角度，全向轮填 0，麦轮通常为 ±π/4。单轮半径留空时使用公共半径。"
  };
  const binding=(w,i)=>{
    const options=choices.map(m=>`<option value="${esc(m.name)}" ${m.name===w.axis?"selected":""}>
      ${esc(m.name)} · ${busKey(m.bus).toUpperCase()} #${esc(m.id)}</option>`);
    const axis=choices.find(m=>m.name===w.axis);
    return `<div class="wheel-row" data-row="${i}">
      <div class="binding">
       <b><span>${i+1}</span>轮 ${i+1}</b>
       <select aria-label="轮 ${i+1} 电机" data-wheel="${i}" data-prop="axis">
        <option value="">选择速度轴</option>${options.join("")}</select>
       <select aria-label="轮 ${i+1} 方向" data-wheel="${i}" data-prop="direction">
        <option value="1">+1 正向</option><option value="-1" ${w.direction===-1?"selected":""}>−1 反向</option></select>
       <span class="sign" id="wheelSign${i}"></span>
       <button class="bare icon" data-axis="${i}" ${axis?"":"disabled"} title="编辑对应电机" aria-label="编辑轮 ${i+1} 电机">${icon("next")}</button>
      </div>${layout==="custom"?geometryInputs(w,i):""}</div>`;
  };
  const hint=original?
    "原车使用 CAN1 #1～4。SWA 打开即响应摇杆，先回中。模板会开启两路 24 V 和一路 5 V。":
    "上电前核对 Task_UserInit() 的供电设置，先关 SWA，摇杆回中后再使能。关闭底盘会保留电机。";
  const preset=preview && $("layoutSelect").value==="default";
  const auto=!cfg.motors.length;
  const activation=auto?`启用后将添加 ${c.wheels.length} 台 M3508，使用 CAN1 #1～${c.wheels.length}。`:"启用后可按轮序绑定已有速度轴。";
  drive.innerHTML=`<div class="config-grid">
    <section class="panel drawing-panel">
     <div class="panel-title">${icon("cross")}<h3>轮位预览</h3><span class="tag">${preview?"俯视图":"点击轮号定位"}</span>
      <button class="bare icon" title="放大俯视图" aria-label="放大俯视图" id="zoomPlan">${icon("zoom")}</button>
     </div>
     <div class="drawing" id="wheelSketch"></div>
     <div class="legend"><span><i class="arrow-key"></i>滚动正向</span><span><b>X</b> 向右</span><span><b>Y</b> 向前</span></div>
    </section>
    <section class="panel parameters">
     <div class="panel-title">${icon("sliders")}<h3>底盘参数</h3>
      ${preview?'<span class="tag">预设值</span>':original?`<button class="bare" id="customizeChassis">${icon("lockopen")}自定义</button>`:""}
     </div>
     <div class="section">
      <div class="fields">${fields([...geometry,"wheel_radius_mm","wheel_max_rad_s","v_max_m_s","w_max_rad_s"])}</div>
      ${preview?`<button class="primary" data-enable="enableChassis">${icon("plus")}启用此布局</button>`:original?
        `<p class="hint row">${icon("lock")}原车参数已锁定，点击“自定义”后可编辑。</p>`:""}
      <details class="measure" ${preview||original?"hidden":""}>
       <summary>${icon("ruler")}尺寸换算</summary>
       <div class="row wrap">
        <select id="measureKind" aria-label="测量方式">
         ${layout==="omni4"?'<option value="diagonal">对角轮心距</option><option value="adjacent">正方形边长</option><option value="rectangle">左右轮距与前后轴距</option>':""}
         ${layout==="omni3"?'<option value="adjacent">等边三角形边长</option>':""}
         <option value="diameter">车轮外径</option>
        </select>
        <input type="number" step="any" min="0" id="measured" aria-label="实测长度 · mm" placeholder="实测值 · mm">
        <input type="number" step="any" min="0" id="measuredY" hidden aria-label="前后轴距 · mm" placeholder="前后轴距 · mm">
        <button id="applyMeasure">换算填入</button>
       </div>
      </details>
     </div>
    </section>
   </div>
   ${preview?
    `<div class="panel starter">
      <div class="panel-title">${icon("layers")}<h3>轮组预设</h3><span class="tag">尚未启用</span></div>
      <div class="section">
       <div class="row plans">${c.wheels.map((_,i)=>`<div><span>轮 ${i+1}</span><b>${auto?"M3508 · #"+(i+1):"待绑定"}</b></div>`).join("")}</div>
       <p class="hint" id="deployHint">${activation}同时启用 FS-i6X 和右 Y 定角。${preset?"原车参数固定。":""}其他总线或编号组请使用“轮组设置”。</p>
       <p class="hint">${help[layout]}</p>
      </div>
     </div>`:
    `<p class="guide" id="wheelSummary" aria-live="polite"></p>
     <div class="panel bindings">
      <div class="panel-title">${icon("link")}<h3>轮位绑定</h3>
       <button data-goto="axes" class="bare">电机管理${icon("next")}</button>
      </div>
      <div class="section">
       <div class="binding-head"><span>轮号</span><span>速度轴 / CAN 编号</span><span>安装方向</span><span>X · Y · 旋转</span></div>
       ${c.wheels.map(binding).join("")}
       <p class="hint">${help[layout]} 负向安装会反转对应轮速。</p>
      </div>
     </div>
     <div class="panel">
      <div class="panel-title">${icon("remote")}<h3>遥控与航向</h3>
       <button data-goto="radio" class="bare">遥控映射${icon("next")}</button></div>
      <div class="section">${fields(["heading"])}
       ${c.heading?`<p class="hint">右 Y 指定目标航向，回中转回上电零位。航向或角速度失联会停机。</p>
        <div class="fields">${fields(["angle_kp","gyro_kp","angle_dead_rad"])}</div>`:
        '<p class="hint">仅左杆控制平移，右 Y 不参与控制或解锁。</p>'}
       <p class="hint">右 X 和 SWB 无功能。旧版工程请重新导出完整工程，增量包不更新底盘任务。</p>
      </div></div>
      <p class="note row" id="deployHint">${icon("info")}${hint}</p>`}`;
  for (const node of drive.querySelectorAll("input,select,#applyMeasure")) node.disabled=preview||!!original;
  $("zoomPlan").onclick=()=>{
    $("bigSketch").innerHTML=chassisDrawing(c,true);
    $("sketchNote").textContent=help[layout]+" 箭头表示滚动正向，正旋转为逆时针。轮体和支架仅供示意。";
    $("sketchDialog").showModal();
  };
  if (preview) {
    $("wheelSketch").innerHTML=chassisDrawing(c);
    return;
  }
  if (original) $("customizeChassis").onclick=()=>switchLayout("omni4");
  $("measureKind").onchange=()=>{
    const pair=$("measureKind").value==="rectangle";
    $("measuredY").hidden=!pair;
    $("measured").placeholder=pair?"左右轮距 · mm":"实测值 · mm";
  };
  $("applyMeasure").onclick=()=>{
    const kind=$("measureKind").value;
    const x=$("measured").valueAsNumber, y=$("measuredY").valueAsNumber;
    if (!(x>0) || (kind==="rectangle" && !(y>0))) return toast("请填写正数长度");
    const update={};
    if (kind==="diameter") update.wheel_radius_mm=x/2;
    else if (kind==="rectangle") {
      update.wheel_distance_mm=Math.hypot(x,y)/2;
      update.mount_angle_rad=Math.atan2(x,y);
    } else if (kind==="adjacent") {
      update.wheel_distance_mm=x/Math.sqrt(layout==="omni3"?3:2);
      if (layout==="omni4") update.mount_angle_rad=Math.PI/4;
    } else update.wheel_distance_mm=x/2;
    for (const [key,v] of Object.entries(update)) {
      const f=manifest.deployment.chassis[key] || spec.fields[key];
      if (!Number.isFinite(v) || v<f.min || v>f.max)
        return toast("请核对实测值，"+f.label+" 须在 "+f.min+" 至 "+f.max+" 之间");
      if (key.endsWith("_mm")) update[key]=Number(v.toFixed(6));
    }
    Object.assign(c,update);
    if ("mount_angle_rad" in update) c.layout=layout;
    for (const key in update) {
      const node=drive.querySelector('[data-param="'+key+'"]');
      node.value=c[key];showPrecision(node);
    }
    $("measured").value=$("measuredY").value="";
    wheelSummary();change(0);
    toast("已根据实测值更新几何参数");
  };
  wheelSummary();
}

function matchesDefaults(obj,defaults) {
  return Object.entries(defaults).every(([key,value])=>obj[key]===value);
}

// 只在创建底盘时判断默认配置，读取已有工程时不改动其模式、供电和校准值。
function setChassisDefaults(next) {
  const wheel=manifest.deployment.wheel_motor;
  const original=matchesDefaults(next.remote,setupDefaults("remote")) &&
    matchesDefaults(next.chassis,setupDefaults("chassis")) &&
    next.chassis.wheels.every(({axis,direction},i)=>{
      const m=next.motors.find(m=>m.name===axis);
      return m && direction===1 && m.bus==="CAN_BUS_1" && Number(m.id)===i+1 &&
        matchesDefaults(m,wheel) && m.gear_ratio===manifest.drivers.dji.ratios[wheel.model];
    });
  if (original) next.modules=[...new Set([...next.modules,"can1"])];
  next.chassis.profile=original?"default":"custom";
  return next;
}

function addPresetWheel(project,bus,id,n) {
  while (project.motors.some(m=>m.name.toLowerCase()==="wheel_"+n)) n++;
  const name="wheel_"+n;
  project.motors.push(fillDefaults({...manifest.deployment.wheel_motor,bus,id,name}));
  return name;
}

// 添加轮组时先校验完整候选配置，冲突时保留当前工程。
function addWheelGroup(base,bus,first,heading=manifest.deployment.chassis.heading.default,key="default") {
  const next=clone(base);
  next.modules=[...new Set([...next.modules,busKey(bus),"chassis"])];
  next.remote??=setupDefaults("remote");
  const bindings=[];
  for (let i=0;i<wheelCount(key);i++) {
    const name=addPresetWheel(next,bus,first+i,i+1);
    bindings.push({axis:name,direction:next.chassis?.wheels[i]?.direction??1});
  }
  bindLayout(next,key,bindings);
  next.chassis.heading=heading;
  return key==="default"?setChassisDefaults(next):next;
}

function enableDrive(base,key) {
  if (!base.motors.length) return addWheelGroup(base,"CAN_BUS_1",1,undefined,key);
  const next=clone(base);
  next.modules=[...new Set([...next.modules,"chassis"])];
  next.remote??=setupDefaults("remote");
  const group=Array.from({length:wheelCount(key)},(_,i)=>next.motors.find(m=>m.bus==="CAN_BUS_1" &&
    m.driver==="dji" && m.model==="DJI_M3508" && m.mode==="speed" && Number(m.id)===i+1));
  const complete=group.every(Boolean);
  bindLayout(next,key,group.map(m=>({axis:complete?m.name:"",direction:1})));
  if (!complete) return next;
  // 手动新建的单轴电机仍是低速调试参数。仅整组未调参时换成底盘默认值。
  const single=fillDefaults({driver:"dji",model:"DJI_M3508",mode:"speed"});
  delete single.id;
  if (group.every(m=>matchesDefaults(m,single))) {
    for (const m of group) Object.assign(m,manifest.deployment.wheel_motor);
  }
  return key==="default"?setChassisDefaults(next):next;
}

// 只为连续的 M3508 预设组补第 4 轮。其他同号轴须由用户明确选择。
function fourthWheel(project,bindings) {
  const group=bindings.map(w=>project.motors.find(m=>m.name===w.axis));
  const bus=group[0]?.bus, first=Number(group[0]?.id);
  const matches=(m,i)=>m?.name==="wheel_"+(i+1) && m.bus===bus && Number(m.id)===first+i &&
    m.driver==="dji" && m.model==="DJI_M3508" && m.mode==="speed";
  if (![1,5].includes(first) || !group.every(matches)) return "";
  const used=project.motors.find(m=>m.bus===bus && Number(m.id)===first+3);
  if (used) return matches(used,3)?used.name:"";
  if (project.motors.length>=manifest.project.max_motors) return "";
  return addPresetWheel(project,bus,first+3,4);
}

function clearLayoutUndo() {
  $("undoLayout").hidden=true;
  $("undoLayout").onclick=null;
}

// 切换布局会重建轮位、部分电机和 VOFA 通道。下一次配置编辑或加载工程时撤销入口失效。
function applyLayoutChange(before) {
  const wasDirty=dirty;
  renderMotors();change(0);
  $("undoLayout").hidden=false;
  $("undoLayout").onclick=()=>{
    cfg=before;
    renderMotors();change(0);
    dirty=wasDirty;
    toast("已恢复切换前的配置");
  };
}

function switchLayout(key) {
  const old=cfg.chassis;
  if (!old) return;
  const before=clone(cfg);
  const count=wheelCount(key);
  const bindings=old.wheels.slice(0,count);
  if (count>bindings.length) bindings.push({axis:fourthWheel(cfg,bindings),direction:1});
  bindLayout(cfg,key,bindings);
  applyLayoutChange(before);
  if (count<old.wheels.length) toast("轮 4 已解除绑定，原电机仍保留在电机列表中");
  else if (bindings.some(w=>!w.axis)) toast("请添加或选择缺少的速度轴");
  else if (count>old.wheels.length) toast("已绑定轮 4，请核对电调编号、方向和限幅");
}

function wireDeployment() {
  $("layoutSelect").innerHTML=$("newLayout").innerHTML=layoutOptions();
  $("layoutSelect").onchange=e=>cfg.chassis?switchLayout(e.target.value):renderDeployment();
  $("newLayout").onchange=()=>drawLayoutBar($("newLayouts"),$("newLayout"));
  for (const [bar,select] of [["layoutBar","layoutSelect"],["newLayouts","newLayout"]]) {
    $(bar).onclick=e=>{
      const key=e.target.closest("button")?.dataset.layout;
      if (!key || key===$(select).value) return;
      $(select).value=key;
      $(select).dispatchEvent(new Event("change"));
      $(bar).querySelector('[aria-pressed="true"]').focus({preventScroll:true});
    };
  }
  $("newChassis").onclick=()=>{
    $("newDialog").close();
    const base={schema_version:manifest.schema_version,project_name:"RC_Chassis",modules:[],motors:[]};
    setProject(addWheelGroup(base,"CAN_BUS_1",1,undefined,$("newLayout").value),manifest.default_directory);
  };
  $("driveLayout").onchange=()=>{
    const n=wheelCount($("driveLayout").value);
    $("driveGroup").options[0].text="1–"+n+" · TX 0x200";
    $("driveGroup").options[1].text="5–"+(n+4)+" · TX 0x1FF";
  };
  $("quickAdd").onclick=()=>{
    $("driveLayout").innerHTML=layoutOptions(!cfg.chassis);
    $("driveLayout").value=$("layoutSelect").value;
    $("driveLayout").onchange();
    $("driveBus").value=filter || manifest.buses[0];
    $("driveGroup").value="1";
    $("driveHeading").checked=cfg.chassis?.heading ?? manifest.deployment.chassis.heading.default;
    $("driveError").textContent="";
    $("driveDialog").showModal();
  };
  $("createWheels").onclick=async()=>{
    const dialog=$("driveDialog");
    dialog.inert=true;
    try {
      const next=addWheelGroup(cfg,$("driveBus").value,Number($("driveGroup").value),$("driveHeading").checked,$("driveLayout").value);
      const checked=await api("validate",next);
      if (!dialog.open) return;
      if (!checked.ok) throw new Error(checked.errors.join("；"));
      cfg=checked.config;
      dialog.close();
      filter="";active=-1;removed=null;
      renderMotors();change(0);
    } catch (error) { $("driveError").textContent=error.message; }
    finally {dialog.inert=false;}
  };
  $("enableChassis").onchange=e=>{
    const before=clone(cfg);
    if (e.target.checked) {
      cfg=enableDrive(cfg,$("layoutSelect").value);
    } else {
      choose("chassis",false);
      delete cfg.chassis;
      if (!cfg.modules.includes("remote")) delete cfg.remote;
    }
    applyLayoutChange(before);
  };
  $("enableRemote").onchange=e=>{
    choose("remote",e.target.checked);
    if (e.target.checked) cfg.remote=setupDefaults("remote");
    else delete cfg.remote;
    renderDeployment();change(0);
  };
  $("radio").oninput=$("deploy").oninput=e=>{
    const node=e.target, {section,param,wheel,prop}=node.dataset;
    if (node.type==="number" && (section||prop)) showPrecision(node);
    if (section) {
      if (param==="mount_angle_rad" && !cfg.chassis.layout) cfg.chassis.layout="omni4";
      cfg[section][param]=node.type==="checkbox"?node.checked:node.value===""?null:Number(node.value);
      if (param==="heading") renderDeployment();
    } else if (wheel!==undefined) {
      const target=cfg.chassis.wheels[wheel];
      if (prop==="radius_mm" && node.value==="") delete target[prop];
      else target[prop]=prop==="axis"?node.value:node.value===""?null:Number(node.value);
      if (prop==="axis") $("driveSetup").querySelector('[data-axis="'+wheel+'"]').disabled=!node.value;
    } else return;
    wheelSummary();change();
  };
  $("copyProject").onclick=()=>setProject(cfg,manifest.default_directory);
}

// 选择信号不会自动创建电机、开启底盘或改动遥控配置。
function vofaAvailable(group) {
  return group.source==="heading" ? !!cfg.chassis?.heading : !!cfg[group.source];
}

function vofaSignals(group) {
  return Object.keys(group.signals).filter(k=>k!=="wheel_4" || cfg.chassis?.wheels.length!==3);
}

function vofaKeys(availableOnly=false, defaultsOnly=false) {
  return manifest.usb_vofa.groups.filter(g=>(!availableOnly || vofaAvailable(g)) && (!defaultsOnly || !g.optional))
    .flatMap(vofaSignals);
}

function renderVofa() {
  const spec=manifest.usb_vofa, setup=cfg.usb_vofa, available=vofaKeys(true);
  $("enableVofa").checked=!!setup;
  $("navVofa").hidden=!setup;
  $("vofaEntry").hidden=!!available.length;
  $("enableVofa").disabled=!setup && !available.length;
  $("vofaOptions").hidden=!setup;
  $("vofaSummary").textContent="";
  $("vofaHint").textContent=!available.length?"先启用底盘或 FS-i6X 遥控器，即可选择波形信号。":
    setup?"USB CDC · JustFloat，按原车顺序发送选中的信号。":
    "可选 "+available.length+" 路信号，开启后自动配置 USB CDC 和绘图驱动。";
  if (!setup) return;
  const keys=setup.channels, n=keys.length;
  $("vofaSummary").textContent=n+" 路 · "+1000/setup.period_ms+" Hz · "+(n?(n+1)*4:0)+" B/帧";
  $("vofaPeriod").value=String(setup.period_ms);
  $("vofaGroups").innerHTML=spec.groups.map((group,i)=>{
    const enabled=vofaAvailable(group), names=vofaSignals(group);
    const all=names.every(k=>keys.includes(k));
    if (!enabled && !names.some(k=>keys.includes(k))) return "";
    const inputs=names.map(k=>{
      const label=group.signals[k];
      const ch=keys.indexOf(k);
      return `<label class="signal"><input type="checkbox" data-signal="${k}" ${ch>=0?"checked":""}
        ${!enabled && ch<0?"disabled":""}>${esc(label)}<b>${ch>=0?"CH"+ch:""}</b></label>`;
    }).join("");
    return `<section class="signal-group ${enabled?"":"unavailable"}">
      <div class="row wrap"><h3>${esc(group.label)}</h3><small>${esc(group.unit)}</small>
       <span class="fill"></span>
       ${enabled?`<button class="bare" data-only="${i}">只看这组</button>`:"数据源已关闭"}
       <button data-group="${i}">${all || !enabled?"取消整组":"全选整组"}</button>
      </div><div class="signal-grid">${inputs}</div>
      ${group.hint?`<p class="hint">${esc(group.hint)}</p>`:""}</section>`;
  }).join("");
}

function wireVofa() {
  const spec=manifest.usb_vofa;
  $("vofaPeriod").innerHTML=spec.periods_ms.map(ms=>`<option value="${ms}">${ms} ms · ${1000/ms} Hz</option>`).join("");
  $("enableVofa").onchange=e=>{
    const on=e.target.checked;
    choose("usb_vofa",on);
    if (on) cfg.usb_vofa={period_ms:spec.default_period_ms,channels:vofaKeys(true,true)};
    else delete cfg.usb_vofa;
    $("vofaOptions").open=on;
    renderVofa();change(0);
  };
  function select(keys) {
    // 固定按清单顺序编号，取消前面的信号后，后续通道自动前移。
    cfg.usb_vofa.channels=vofaKeys().filter(k=>keys.has(k));
    renderVofa();change(0);
  }
  $("vofaPeriod").onchange=e=>{
    cfg.usb_vofa.period_ms=Number(e.target.value);
    renderVofa();change(0);
  };
  $("vofaGroups").onchange=e=>{
    const key=e.target.dataset.signal, keys=new Set(cfg.usb_vofa.channels);
    if (e.target.checked) keys.add(key); else keys.delete(key);
    select(keys);
    $("vofaGroups").querySelector(`[data-signal="${key}"]`)?.focus({preventScroll:true});
  };
  $("vofaOptions").onclick=e=>{
    const button=e.target.closest("button");
    if (!button) return;
    const {signals,only,group}=button.dataset;
    if (signals) return select(new Set(signals==="all"?vofaKeys(true):[]));
    const item=spec.groups[only??group], names=vofaSignals(item);
    if (only!==undefined) return select(new Set(names));
    const keys=new Set(cfg.usb_vofa.channels);
    const remove=!vofaAvailable(item) || names.every(k=>keys.has(k));
    for (const k of names) if (remove) keys.delete(k); else keys.add(k);
    select(keys);
  };
}
