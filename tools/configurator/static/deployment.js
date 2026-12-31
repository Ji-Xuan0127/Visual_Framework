/* 本地页面与 Pages 共用。默认值、单位、取值范围均来自同一份 manifest。 */
"use strict";

function setupDefaults(key) {
  return Object.fromEntries(Object.entries(manifest.deployment[key]).map(([k,f])=>[k,f.default]));
}

function setupField(key,k) {
  const f=manifest.deployment[key][k] ?? manifest.deployment.layouts[cfg.chassis.layout||"omni4"].fields[k];
  const value=k in cfg[key]?cfg[key][k]:f.default;
  const attr=`data-section="${key}" data-param="${k}"`;
  if (f.type==="boolean") return `<label class="check">
    <input type="checkbox" ${attr} ${value?"checked":""}>${esc(f.label)}</label>`;
  let control;
  if (f.type==="channel" || f.type==="direction") {
    const sw=k==="swa_dir";
    const options=f.type==="channel" ? Array.from({length:16},(_,i)=>[i+1,"CH"+(i+1)]) :
      [[1,sw?"高档":"+1 正向"],[-1,sw?"低档":"−1 反向"]];
    control=`<select ${attr}>${options.map(([n,t])=>
      `<option value="${n}" ${n===value?"selected":""}>${t}</option>`).join("")}</select>`;
  } else {
    control=`<input type="number" required ${attr} min="${f.min}" max="${f.max}"
      step="${f.type==="integer"?1:"any"}" value="${esc(value)}">`;
  }
  return `<label class="field"><span>${esc(f.label)}</span>${control}</label>`;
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

function wheelPlan(c) {
  const poses=ChassisGeometry.placements(c);
  const scale=68/Math.max(1,...poses.flatMap(p=>[Math.abs(p.x_mm),Math.abs(p.y_mm)]));
  const wheels=poses.map((p,i)=>{
    const x=p.x_mm*scale,y=-p.y_mm*scale;
    const a=-p.angle_rad*180/Math.PI;
    const roller=(p.roller_rad||0)*180/Math.PI;
    return `<g transform="translate(${x} ${y})">
      <g transform="rotate(${a})">
        <rect x="-16" y="-8" width="32" height="16" rx="5" fill="#14475a"/>
        ${[-8,0,8].map(k=>`<path transform="translate(${k} 0) rotate(${-roller})" d="M0 -5V5" stroke="#91ccc4" stroke-width="2"/>`).join("")}
        <path d="M16 0H28 M23 -4L28 0L23 4" stroke="#007566" fill="none" stroke-width="2"/>
      </g>
      <text x="${x<0?-19:19}" y="${y<0?-12:20}" text-anchor="middle">${i+1}</text>
    </g>`;
  }).join("");
  $("wheelSketch").innerHTML=`<svg role="img" aria-label="轮位俯视图" viewBox="-108 -108 216 216">
    <g stroke="#90a6af" stroke-width="1.2" fill="none"><path d="M-36 0H36l-5 -4m5 4l-5 4M0 36V-36l-4 5m4 -5l4 5"/>
    <circle r="4" fill="white"/></g>
    <text x="38" y="4">X</text><text x="-4" y="-40">Y</text>${wheels}</svg>`;
}

function wheelSummary() {
  const c=cfg.chassis;
  if (!c) return;
  const limits=c.wheels.map(w=>cfg.motors.find(m=>m.name===w.axis)?.limit);
  const box=$("wheelSummary");
  $("wheelSketch").replaceChildren();
  c.wheels.forEach((_,i)=>$("wheelSign"+i).textContent="");
  const geom=manifest.deployment.layouts[c.layout||"omni4"].fields;
  const valid=(v,f)=>Number.isFinite(v) && v>=f.min && v<=f.max;
  const complete=Object.entries(geom).every(([k,f])=>valid(k in c?c[k]:f.default,f)) &&
    (c.layout!=="custom" || c.wheels.every(w=>Object.entries(manifest.deployment.wheel_geometry)
      .every(([k,f])=>(k==="radius_mm" && w[k]===undefined) || valid(w[k],f))));
  if (!complete || ![c.wheel_max_rad_s,c.v_max_m_s,c.w_max_rad_s,c.wheel_radius_mm,c.wheel_distance_mm]
      .every(n=>Number.isFinite(n) && n>0)) {
    box.textContent="请填写有效的几何参数和速度上限。";
    return;
  }
  wheelPlan(c);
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
  box.textContent=`单轴运动上限　X ${x} m/s　Y ${y} m/s　`+(c.heading?
    `旋转 ${w} rad/s。混合指令等比限幅。`:"当前仅平移。");
}

function renderDeployment() {
  renderVofa();
  const c=cfg.chassis, r=cfg.remote;
  const original=c?.profile==="default";
  const selector=$("layoutSelect");
  const selected=c?layoutKey(c):selector.value||"default";
  selector.innerHTML=layoutOptions(!c||original);
  selector.value=selected;
  $("customizeChassis").hidden=!original;
  $("quickAdd").hidden=!!c?.wheels.some(w=>w.axis);
  $("enableChassis").checked=!!c;
  $("enableRemote").checked=!!r;
  $("enableRemote").disabled=!!c;
  $("deployHint").textContent=original?
    "默认使用 CAN1 #1～4。SWA 打开即响应摇杆，请先回中。模板的 Task_UserInit() 会开启两路 24 V 和一路 5 V。":c?
    "自定义底盘请核对 Task_UserInit() 的供电设置。上电先关 SWA，摇杆回中后再切到使能档。关闭底盘会保留电机。":
    "选择布局后启用底盘。无电机时自动添加 CAN1 的 M3508，已有电机可按轮序绑定。";
  const drive=$("driveSetup"), remote=$("remoteSetup");
  drive.hidden=!c;
  remote.hidden=!r;
  const opened=remote.querySelector("details")?.open;
  if (c) {
    const fields=keys=>keys.map(k=>setupField("chassis",k)).join("");
    const choices=cfg.motors.filter(m=>manifest.deployment.velocity_modes.includes(m.mode));
    const binding=(w,i)=>{
      const options=choices.map(m=>`<option value="${esc(m.name)}" ${m.name===w.axis?"selected":""}>
        ${esc(m.name)} · ${busKey(m.bus).toUpperCase()} #${esc(m.id)}</option>`);
      return `<div class="binding">
        <b>轮 ${i+1}<small id="wheelSign${i}"></small></b>
        <select aria-label="轮 ${i+1} 电机" data-wheel="${i}" data-prop="axis">
         <option value="">选择速度轴</option>${options.join("")}</select>
        <select aria-label="轮 ${i+1} 方向" data-wheel="${i}" data-prop="direction">
         <option value="1">+1 正向</option><option value="-1" ${w.direction===-1?"selected":""}>−1 反向</option></select></div>${layout==="custom"?geometryInputs(w,i):""}`;
    };
    const layout=c.layout||"omni4", spec=manifest.deployment.layouts[layout];
    const geometry=Object.keys(spec.fields);
    if (layout==="omni4" || layout==="omni3") geometry.unshift("wheel_distance_mm");
    const help={
      omni4:"轮 1 的滚动正向从 +X 逆时针量起，其余三轮镜像对称。四个轮心到中心等距，滚动方向沿圆周切线。",
      omni3:"轮 1 的滚动正向从 +X 逆时针量起。轮 2、3 每次逆时针增加 2π/3，轮心沿圆周等间隔分布。",
      mecanum4:"轮序为左前、右前、右后、左后。滚子轴线俯视呈 X 型，滚动正向均朝前。轮距和轴距量到轮心。",
      custom:"以旋转中心为原点，从 +X 逆时针量滚动角。滚子偏角为投影方向相对滚动方向的角度，全向轮填 0，麦轮通常为 ±π/4。单轮半径留空时使用公共半径。"
    };
    drive.innerHTML=`<h3>${esc(spec.label)}${layout==="custom"?" · "+c.wheels.length+" 轮":""}</h3>
      <div class="wheel-plan"><div id="wheelSketch"></div>
        <p><b>俯视 · +X 向右，+Y 向前</b>${help[layout]}<br>箭头表示滚动正向，正旋转为逆时针。</p>
      </div>
      <div class="fields">${fields([...geometry,"wheel_radius_mm","wheel_max_rad_s","v_max_m_s","w_max_rad_s"])}</div>
      <details class="measure">
        <summary>用轮心间距或轮径换算</summary>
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
      <p class="guide hint" id="wheelSummary"></p>
      <div class="advanced"><h3>轮位绑定 · 符号依次表示 +X、+Y、正旋转的投影</h3>
        ${c.wheels.map(binding).join("")}
        <p class="hint">安装方向为 −1 时反转该轮输出。减速比在电机卡片内设置。</p>
      </div>
      <div class="advanced">${fields(["heading"])}
       ${c.heading?`<p class="hint">右 Y 指定目标航向，回中转回上电零位。航向或角速度失联会停机。</p>
        <div class="fields">${fields(["angle_kp","gyro_kp","angle_dead_rad"])}</div>`:
        '<p class="hint">仅左杆控制平移，右 Y 不参与控制或解锁。需要定角时请接入 HWT101CT 并勾选上方选项。</p>'}
       <p class="hint">右 X 和 SWB 无功能。旧版工程请重新导出完整工程，增量包不更新底盘任务。</p>
      </div>`;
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
      for (const key in update) drive.querySelector('[data-param="'+key+'"]').value=c[key];
      $("measured").value=$("measuredY").value="";
      wheelSummary();change(0);
      toast("已根据实测值更新几何参数");
    };
    wheelSummary();
  } else drive.replaceChildren();
  if (r) {
    const fields=keys=>keys.map(k=>setupField("remote",k)).join("");
    remote.innerHTML=`<details ${opened || !c?"open":""}><summary>FS-i6X · UART5 / SBUS · 通道与校准</summary>
      <p class="hint">左杆控制平移，使用圆形死区。${original?"右 Y 每度 4.3139 刻度，航向外环处理死区。":"右 Y 在死区内输出 0 rad，超出后按偏移量换算目标角度。"}</p>
      ${["left_x","left_y","right_y"].map(k=>`<div class="setup-row">${fields([k,k+"_mid",k+"_dir"])}</div>`).join("")}
      <div class="advanced">
       <div class="fields">${fields(["stick_range","angle_scale","dead_zone","timeout_ms"])}</div>
       <div class="fields">${fields(["swa","swa_dir","switch_mid"])}</div>
       <p class="hint">以下通道仅保留原始读数，不参与解锁或底盘控制。</p>
       <div class="fields">${fields(["right_x","swb","vra","vrb","swc","swd"])}</div>
      </div></details>`;
  } else remote.replaceChildren();
  for (const node of $("deploy").querySelectorAll("#driveSetup input, #driveSetup select, #driveSetup button, #remoteSetup input, #remoteSetup select"))
    node.disabled=original;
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

function switchLayout(key) {
  const old=cfg.chassis;
  if (!old) return;
  const count=wheelCount(key);
  const bindings=old.wheels.slice(0,count);
  if (count>bindings.length) bindings.push({axis:fourthWheel(cfg,bindings),direction:1});
  bindLayout(cfg,key,bindings);
  renderMotors();change(0);
  if (count<old.wheels.length) toast("轮 4 已解除绑定，原电机仍保留在电机列表中");
  else if (bindings.some(w=>!w.axis)) toast("请添加或选择缺少的速度轴");
  else if (count>old.wheels.length) toast("已绑定轮 4，请核对电调编号、方向和限幅");
}

function wireDeployment() {
  $("newLayout").innerHTML=layoutOptions();
  $("layoutSelect").onchange=e=>switchLayout(e.target.value);
  $("newChassis").onclick=()=>{
    $("newDialog").close();
    const base={schema_version:manifest.schema_version,project_name:"RC_Chassis",modules:[],motors:[]};
    setProject(addWheelGroup(base,"CAN_BUS_1",1,undefined,$("newLayout").value),manifest.default_directory);
  };
  $("customizeChassis").onclick=()=>switchLayout("omni4");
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
    if (e.target.checked) {
      cfg=enableDrive(cfg,$("layoutSelect").value);
    } else {
      choose("chassis",false);
      delete cfg.chassis;
      if (!cfg.modules.includes("remote")) delete cfg.remote;
    }
    renderMotors();change(0);
  };
  $("enableRemote").onchange=e=>{
    choose("remote",e.target.checked);
    if (e.target.checked) cfg.remote=setupDefaults("remote");
    else delete cfg.remote;
    renderDeployment();change(0);
  };
  $("deploy").oninput=e=>{
    const node=e.target, {section,param,wheel,prop}=node.dataset;
    if (section) {
      if (param==="mount_angle_rad" && !cfg.chassis.layout) cfg.chassis.layout="omni4";
      cfg[section][param]=node.type==="checkbox"?node.checked:node.value===""?null:Number(node.value);
      if (param==="heading") renderDeployment();
    } else if (wheel!==undefined) {
      const target=cfg.chassis.wheels[wheel];
      if (prop==="radius_mm" && node.value==="") delete target[prop];
      else target[prop]=prop==="axis"?node.value:node.value===""?null:Number(node.value);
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
  $("enableVofa").disabled=!setup && !available.length;
  $("vofaOptions").hidden=!setup;
  $("vofaSummary").textContent="";
  $("vofaHint").textContent=!available.length?"先启用下方的底盘或 FS-i6X 遥控器。":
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
