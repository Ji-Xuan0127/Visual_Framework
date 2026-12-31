/* 桌面分区导航、查找和校验定位。搜索与分区不写入 project_config.json。 */
"use strict";

function showView(id) {
  for (const section of document.querySelectorAll("[data-view]")) section.hidden=section.id!==id;
  for (const item of document.querySelectorAll("[data-nav]")) {
    if (item.dataset.nav===id) item.setAttribute("aria-current","page");
    else item.removeAttribute("aria-current");
  }
  window.scrollTo({top:0});
}

// 仅缩短显示，保留输入框原值和项目中的精度，编辑时显示完整数字。
function showPrecision(input) {
  const box=input.parentElement;
  if (Number.isFinite(input.valueAsNumber) && input.value.length>9) {
    const n=input.valueAsNumber;
    const short=Number(n.toFixed(6));
    box.dataset.short=short===0 && n!==0?n.toExponential(3):String(short);
    box.title=input.value;
  } else {
    delete box.dataset.short;
    box.removeAttribute("title");
  }
}

function showBusLinks() {
  $("navMotors").textContent=cfg.motors.length;
  $("busLinks").innerHTML=manifest.buses.map(bus=>{
    const key=busKey(bus), n=cfg.motors.filter(m=>m.bus===bus).length;
    const on=cfg.modules.includes(key);
    return `<button data-filter="${bus}" class="${key} ${on?"online":n?"conflict":""}" title="查看 ${key.toUpperCase()} 电机">
      <i></i>${key.toUpperCase()}<span>${on?n+" 台":n?"未启用":"关闭"}</span>${icon("next")}</button>`;
  }).join("");
}

function searchMotors() {
  const term=$("axisSearch").value.trim().toLowerCase();
  let visible=0;
  const cards=$("motors").querySelectorAll(".motor");
  for (const card of cards) {
    const m=cfg.motors[Number(card.dataset.i)], d=manifest.drivers[m.driver];
    const info=[m.name,m.driver,d.label,m.model,d.models?.[m.model],d.modes[m.mode],
      busKey(m.bus),"#"+m.id,card.querySelector(".quick-ids,.address")?.textContent].join(" ");
    card.hidden=!info.toLowerCase().includes(term);
    if (!card.hidden) visible++;
  }
  $("noAxes").hidden=!cards.length || !!visible;
  $("all").hidden=!term && !filter;
  $("count").textContent=term||filter ? visible+" / "+cfg.motors.length : visible;
}

function searchModules() {
  const term=$("moduleSearch").value.trim().toLowerCase();
  let results=0;
  for (const group of $("moduleGrid").children) {
    let any=false;
    const heading=group.querySelector("h3,summary")?.textContent||"";
    for (const input of group.querySelectorAll("[data-module]")) {
      const label=input.parentElement;
      const info=[heading,input.dataset.module,label.textContent,label.title,label.querySelector("small").dataset.extra].join(" ");
      label.hidden=!info.toLowerCase().includes(term);
      if (!label.hidden) any=true;
    }
    group.hidden=!any;
    if (any) results++;
    const details=group.querySelector("details");
    if (details && term && any) details.open=true;
  }
  $("noModules").hidden=!!results;
}

function reveal(node) {
  if (!node) return;
  const details=node.closest("details");
  if (details) details.open=true;
  node.focus({preventScroll:true});
  node.scrollIntoView({block:"center"});
}

function editMotor(i,error="") {
  if (!cfg.motors[i]) return;
  filter="";active=i;$("axisSearch").value="";
  showView("axes");renderMotors();
  const card=$("motors").querySelector(".open");
  const key=error.match(/编号|重叠|冲突|ID/)?"id":error.includes("限幅")?"limit":"name";
  reveal(card.querySelector("input:invalid")||card.querySelector('[data-key="'+key+'"]:enabled')||card.querySelector(".expand"));
}

function jumpToIssue(error) {
  if (error.startsWith("工程名")) return reveal($("projectName"));
  const motor=error.match(/^电机 (\d+) /);
  if (motor) return editMotor(Number(motor[1])-1,error);
  const bus=error.match(/挂载的 CAN(\d) 未开启/);
  if (bus) {
    $("moduleSearch").value="";searchModules();showView("modules");
    return reveal(document.querySelector('[data-module="can'+bus[1]+'"]'));
  }
  if (error.includes("VOFA")) {
    showView("vofa");$("vofaOptions").open=true;
    return reveal($("vofaGroups").querySelector("input:enabled")||$("enableVofa"));
  }
  if (error.startsWith(manifest.modules.remote.label)) {
    showView("radio");
    const fields=[...$("remoteSetup").querySelectorAll("select,input")];
    const channels=fields.filter(f=>manifest.deployment.remote[f.dataset.param].type==="channel");
    const match=fields.find(f=>f.matches(":invalid")||error.includes(manifest.deployment.remote[f.dataset.param].label));
    const duplicate=channels.find((f,i)=>channels.some((g,j)=>i<j && f.value===g.value));
    return reveal(match||duplicate||$("enableRemote"));
  }
  if (error.includes("底盘")) {
    showView("deploy");
    const wheel=error.match(/轮 (\d+)/);
    const scope=wheel?document.querySelector('[data-row="'+(Number(wheel[1])-1)+'"]'):$("driveSetup");
    const first=scope?.querySelector("input:invalid,select:invalid");
    const angle=error.includes("角")||error.includes("轮心")?scope?.querySelector('[data-param="mount_angle_rad"]'):null;
    return reveal(first||angle||$("customizeChassis")||scope?.querySelector("select:enabled,input:enabled")||$("enableChassis"));
  }
  showView("modules");
}

function wireWorkspace() {
  const items=[...document.querySelectorAll("[data-nav]")];
  items.forEach((item,i)=>{
    item.title=item.textContent.trim()+"  (Alt+"+(i+1)+")";
    item.onclick=()=>showView(item.dataset.nav);
  });
  $("busLinks").onclick=e=>{
    const bus=e.target.closest("[data-filter]")?.dataset.filter;
    if (!bus) return;
    showView("axes");$("axisSearch").value="";showBus(bus);
  };
  $("axisSearch").oninput=searchMotors;
  $("moduleSearch").oninput=searchModules;
  $("help").onclick=()=>$("helpDialog").showModal();
  $("checks").onclick=e=>{
    const i=e.target.closest("[data-issue]")?.dataset.issue;
    if (i!==undefined && report?.errors[i]) jumpToIssue(report.errors[i]);
  };
  $("work").addEventListener("click",e=>{
    const data=e.target.closest("button")?.dataset;
    if (data?.goto) showView(data.goto);
    if (data?.enable) $(data.enable).click();
    if (data?.axis) editMotor(cfg.motors.findIndex(m=>m.name===cfg.chassis.wheels[data.axis].axis));
    const i=e.target.closest("[data-position]")?.dataset.position;
    if (i!==undefined && cfg.chassis) {
      const row=$("driveSetup").querySelector('[data-row="'+i+'"]');
      reveal(row.querySelector("select:enabled,button:enabled"));
    }
  });
  document.addEventListener("keydown",e=>{
    if (busy||!cfg||document.querySelector("dialog[open]")||e.repeat||e.ctrlKey||e.metaKey) return;
    if (e.altKey && items[Number(e.key)-1]) {
      e.preventDefault();items[Number(e.key)-1].click();
      return;
    }
    if (e.altKey||e.target.closest("input,select,textarea,[contenteditable]")) return;
    if (e.key==="?") $("help").click();
    if (e.key==="/") {
      const find=$("work").querySelector("[data-view]:not([hidden]) .find input");
      if (find) {e.preventDefault();find.focus();find.select();}
    }
  });
}
