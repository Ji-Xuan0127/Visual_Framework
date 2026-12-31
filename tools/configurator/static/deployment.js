/* 本地页面与 Pages 共用。默认值、单位、取值范围均来自同一份 manifest。 */
"use strict";

function setupDefaults(key) {
  return Object.fromEntries(Object.entries(manifest.deployment[key]).map(([k,f])=>[k,f.default]));
}

function setupField(key,k) {
  const f=manifest.deployment[key][k], value=cfg[key][k];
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

function wheelSummary() {
  const c=cfg.chassis;
  if (!c) return;
  const limits=c.wheels.map(w=>cfg.motors.find(m=>m.name===w.axis)?.limit);
  const box=$("wheelSummary");
  if (![c.wheel_max_rad_s,c.v_max_m_s,c.w_max_rad_s,c.wheel_radius_mm,c.wheel_distance_mm,
        ...limits].every(n=>Number.isFinite(n) && n>0)) {
    box.textContent="绑定四轮并填写有效几何参数后显示理论速度上限。";
    return;
  }
  const max=Math.min(c.wheel_max_rad_s,...limits), edge=max*c.wheel_radius_mm;
  const spin=Math.min(c.w_max_rad_s,edge/c.wheel_distance_mm);
  const linear=Math.min(c.v_max_m_s,edge*Math.SQRT2/1000);
  box.textContent=`纯 X / Y 平移 ≤ ${linear.toFixed(3)} m/s。`+(c.heading?
    `原地旋转 ≤ ${spin.toFixed(3)} rad/s。混合指令四轮等比限幅。`:"当前仅平移。");
  if (max<c.wheel_max_rad_s)
    box.textContent+=" 电机限幅更低，最小为 "+max.toFixed(3)+" rad/s。";
}

function renderDeployment() {
  renderVofa();
  const c=cfg.chassis, r=cfg.remote;
  const original=c?.profile==="default";
  $("customizeChassis").hidden=!original;
  $("quickAdd").hidden=!!c?.wheels.some(w=>w.axis);
  $("enableChassis").checked=!!c;
  $("enableRemote").checked=!!r;
  $("enableRemote").disabled=!!c;
  $("deployHint").textContent=original?
    "默认使用 CAN1 #1～4。SWA 打开即响应摇杆，请先回中。模板的 Task_UserInit() 会开启两路 24 V 和一路 5 V。":c?
    "自定义底盘请核对 Task_UserInit() 的供电设置。上电先关 SWA，摇杆回中后再切到使能档。关闭底盘会保留电机。":
    "勾选底盘默认使用 CAN1 #1～4 的 M3508，或添加其他总线和编号的轮组。";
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
        <b>轮 ${i+1}<small>${["＋＋","−＋","−−","＋−"][i]}</small></b>
        <select aria-label="轮 ${i+1} 电机" data-wheel="${i}" data-prop="axis">
         <option value="">选择速度轴</option>${options.join("")}</select>
        <select aria-label="轮 ${i+1} 方向" data-wheel="${i}" data-prop="direction">
         <option value="1">+1 正向</option><option value="-1" ${w.direction===-1?"selected":""}>−1 反向</option></select></div>`;
    };
    drive.innerHTML=`<h3>四轮全向 · π/4 布局</h3>
      <div class="fields">${fields(["wheel_distance_mm","wheel_radius_mm","wheel_max_rad_s","v_max_m_s","w_max_rad_s"])}</div>
      <details class="measure">
        <summary>用轮心间距或轮径换算</summary>
        <p class="hint">适用于四个轮心构成正方形的底盘。轮径指轮子外径。</p>
        <div class="row wrap">
         <select id="measureKind" aria-label="测量方式">
          <option value="diagonal">对角轮心距</option><option value="adjacent">相邻轮心距</option>
          <option value="diameter">轮径</option>
         </select>
         <input type="number" step="any" min="0" id="measured" aria-label="实测长度 · mm" placeholder="实测值 · mm">
         <button id="applyMeasure">换算填入</button>
        </div>
      </details>
      <p class="guide hint" id="wheelSummary"></p>
      <div class="advanced"><h3>轮位绑定 · 符号依次表示 X、Y 正向投影</h3>
        ${c.wheels.map(binding).join("")}
        <p class="hint">正旋转时四轮同号。方向按实际安装选择，减速比在电机卡片内设置。</p>
      </div>
      <div class="advanced">${fields(["heading"])}
       ${c.heading?`<p class="hint">右 Y 指定目标航向，回中转回上电零位。航向或角速度失联会停机。</p>
        <div class="fields">${fields(["angle_kp","gyro_kp","angle_dead_rad"])}</div>`:
        '<p class="hint">仅左杆控制平移，右 Y 不参与控制或解锁。需要定角时请接入 HWT101CT 并勾选上方选项。</p>'}
       <p class="hint">右 X 和 SWB 无功能。旧版工程请重新导出完整工程，增量包不更新底盘任务。</p>
      </div>`;
    $("applyMeasure").onclick=()=>{
      const kind=$("measureKind").value;
      const key=kind==="diameter"?"wheel_radius_mm":"wheel_distance_mm";
      const spec=manifest.deployment.chassis[key];
      const value=$("measured").valueAsNumber / (kind==="adjacent"?Math.SQRT2:2);
      if (!Number.isFinite(value) || value<spec.min || value>spec.max)
        return toast("请核对实测值，"+spec.label+" 须在 "+spec.min+" 至 "+spec.max+" 之间");
      c[key]=Number(value.toFixed(6));
      drive.querySelector('[data-param="'+key+'"]').value=c[key];
      $("measured").value="";
      wheelSummary();change(0);
      toast("已填入"+(kind==="diameter"?"轮半径":"轮心到中心距离")+" "+c[key]+" mm");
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

// 添加轮组时先校验完整候选配置，冲突时保留当前工程。
function addWheelGroup(base,bus,first,heading=manifest.deployment.chassis.heading.default) {
  const next=clone(base);
  next.modules=[...new Set([...next.modules,busKey(bus),"chassis"])];
  next.remote??=setupDefaults("remote");
  next.chassis={...setupDefaults("chassis"),...next.chassis,heading,wheels:[]};
  for (let i=0;i<4;i++) {
    let n=i+1;
    while (next.motors.some(m=>m.name.toLowerCase()==="wheel_"+n)) n++;
    const name="wheel_"+n;
    next.motors.push(fillDefaults({...manifest.deployment.wheel_motor,bus,id:first+i,name}));
    next.chassis.wheels.push({axis:name,direction:1});
  }
  return setChassisDefaults(next);
}

function enableDrive(base) {
  if (!base.motors.length) return addWheelGroup(base,"CAN_BUS_1",1);
  const next=clone(base);
  next.modules=[...new Set([...next.modules,"chassis"])];
  next.remote??=setupDefaults("remote");
  const group=[1,2,3,4].map(id=>next.motors.find(m=>m.bus==="CAN_BUS_1" &&
    m.driver==="dji" && m.model==="DJI_M3508" && m.mode==="speed" && Number(m.id)===id));
  const complete=group.every(Boolean);
  next.chassis={...setupDefaults("chassis"),wheels:group.map(m=>({axis:complete?m.name:"",direction:1}))};
  if (!complete) return next;
  // 手动新建的四台单轴电机仍是低速调试参数。仅整组未调参时换成底盘默认值。
  const single=fillDefaults({driver:"dji",model:"DJI_M3508",mode:"speed"});
  delete single.id;
  if (group.every(m=>matchesDefaults(m,single))) {
    for (const m of group) Object.assign(m,manifest.deployment.wheel_motor);
  }
  return setChassisDefaults(next);
}

function wireDeployment() {
  $("newChassis").onclick=()=>{
    $("newDialog").close();
    const base={schema_version:manifest.schema_version,project_name:"RC_Chassis",modules:[],motors:[]};
    setProject(addWheelGroup(base,"CAN_BUS_1",1),manifest.default_directory);
  };
  $("customizeChassis").onclick=()=>{
    cfg.chassis.profile="custom";
    renderMotors();change(0);
  };
  $("quickAdd").onclick=()=>{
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
      const next=addWheelGroup(cfg,$("driveBus").value,Number($("driveGroup").value),$("driveHeading").checked);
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
      cfg=enableDrive(cfg);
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
      cfg[section][param]=node.type==="checkbox"?node.checked:node.value===""?null:Number(node.value);
      if (param==="heading") renderDeployment();
    } else if (wheel!==undefined) {
      cfg.chassis.wheels[wheel][prop]=prop==="axis"?node.value:Number(node.value);
    } else return;
    wheelSummary();change();
  };
  $("copyProject").onclick=()=>setProject(cfg,manifest.default_directory);
}

// 选择信号不会自动创建电机、开启底盘或改动遥控配置。
function vofaAvailable(group) {
  return group.source==="heading" ? !!cfg.chassis?.heading : !!cfg[group.source];
}

function vofaKeys(availableOnly=false, defaultsOnly=false) {
  return manifest.usb_vofa.groups.filter(g=>(!availableOnly || vofaAvailable(g)) && (!defaultsOnly || !g.optional))
    .flatMap(g=>Object.keys(g.signals));
}

function renderVofa() {
  const spec=manifest.usb_vofa, setup=cfg.usb_vofa, available=vofaKeys(true);
  $("enableVofa").checked=!!setup;
  $("enableVofa").disabled=!setup && !available.length;
  $("vofaOptions").hidden=!setup;
  $("vofaSummary").textContent="";
  $("vofaHint").textContent=!available.length?"先启用下方的四轮全向底盘或 FS-i6X 遥控器。":
    setup?"USB CDC · JustFloat，按原车顺序发送选中的信号。":
    "可选 "+available.length+" 路信号，开启后自动配置 USB CDC 和绘图驱动。";
  if (!setup) return;
  const keys=setup.channels, n=keys.length;
  $("vofaSummary").textContent=n+" 路 · "+1000/setup.period_ms+" Hz · "+(n?(n+1)*4:0)+" B/帧";
  $("vofaPeriod").value=String(setup.period_ms);
  $("vofaGroups").innerHTML=spec.groups.map((group,i)=>{
    const enabled=vofaAvailable(group), names=Object.keys(group.signals);
    const all=names.every(k=>keys.includes(k));
    if (!enabled && !names.some(k=>keys.includes(k))) return "";
    const inputs=Object.entries(group.signals).map(([k,label])=>{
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
    const item=spec.groups[only??group], names=Object.keys(item.signals);
    if (only!==undefined) return select(new Set(names));
    const keys=new Set(cfg.usb_vofa.channels);
    const remove=!vofaAvailable(item) || names.every(k=>keys.has(k));
    for (const k of names) if (remove) keys.delete(k); else keys.add(k);
    select(keys);
  };
}
