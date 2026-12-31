/* 纯浏览器版本。只读仓库随站点发布的清单和底座，不将用户配置发到网络。
 * 字段、ID 和依赖取自 manifest。发布前与 Python 校验器和 Jinja2 输出逐项比对。 */
"use strict";

function createPages(manifest) {
  const geometry = typeof module==="undefined" ? ChassisGeometry : require("../static/geometry.js");
  const {modules, drivers, fields, rules} = manifest;
  const own = (o,k) => Object.prototype.hasOwnProperty.call(o,k);
  const obj = x => x !== null && typeof x === "object" && !Array.isArray(x);
  const fail = text => {throw new Error(text)};
  const match = (pattern,x) => typeof x === "string" && new RegExp(pattern).exec(x)?.[0] === x;
  const fmt = n => "0x"+n.toString(16).toUpperCase().padStart(3,"0");
  const gm = m => m.model?.startsWith("DJI_GM");
  const reserved = /^(con|prn|aux|nul|com[1-9]|lpt[1-9]|all|clean|help|install|test|package|edit_cache|rebuild_cache|stm32cubemx|STM32_Drivers|USB_Device_Library)$/i;

  function number(k,v) {
    const f = fields[k];
    if (["id","master_id","tx_id","rx_id"].includes(k) && typeof v==="string"
        && /^(0x[0-9a-f]{1,8}|[0-9]{1,10})$/i.test(v)) v=Number(v);
    if (!Number.isFinite(v) || v<f.min || v>f.max || (f.type==="integer" && !Number.isInteger(v)))
      fail(f.label+" 应为 "+f.min+" 至 "+f.max+" 的"+(f.type==="integer"?"整数":"数值"));
    return v;
  }

  function normalize(raw,legacy) {
    if (!obj(raw)) fail("实例必须是对象");
    const {name,bus,driver,mode}=raw;
    if (!match(fields.name.pattern,name) || name.toUpperCase()==="COUNT")
      fail("名称以英文字母开头，限 32 位字母、数字和下划线，不能使用 COUNT");
    if (!manifest.buses.includes(bus)) fail("需选择 CAN1、CAN2 或 CAN3");
    if (typeof driver!=="string" || !own(drivers,driver)) fail("未选择有效的电机驱动");
    const spec=drivers[driver], m={name,bus,driver};
    if (typeof mode!=="string" || !own(spec.modes,mode)) fail("控制模式无效");
    if (legacy && driver==="dji") {
      if (own(raw,"gear_ratio")) fail("旧版配置没有大疆减速比，使用输出轴 rad/s 请设 schema_version 为 2");
      if (mode==="speed") raw={limit:500,kp:1,...raw};
    }
    const keys=[...spec.fields,...(spec.modes_extra[mode]||[])];
    for (const k of Object.keys(raw))
      if (![...keys,"driver","bus","name","tx_id","rx_id"].includes(k)) fail("当前模式不接受参数 "+k);
    for (const k of keys) {
      const f=fields[k];
      if (f.type==="enum") {
        if (typeof raw[k]!=="string" || !own(spec[f.source],raw[k])) fail("请检查"+f.label);
        m[k]=raw[k];
      } else {
        if ((k==="id" || k==="master_id") && !own(raw,k)) fail("请填写"+f.label);
        const fallback = k==="limit" ? spec.limits[mode][0] : k==="period_ms" ? spec.period_ms :
          k==="gear_ratio" && driver==="dji" ? spec.ratios[m.model] : spec.defaults?.[k] ?? f.default;
        m[k]=number(k,own(raw,k)?raw[k]:fallback);
      }
    }
    const max=gm(m)?7:spec.id_max;
    if (m.id>max) fail("电机编号超出 1 至 "+max+" 的范围");
    if (mode!=="HT_BRAKE" && m.limit<=0) fail("目标限幅必须大于 0");
    if (driver==="dji") {
      if (legacy && mode==="speed") {
        const factor=2*Math.PI/(60*m.gear_ratio);
        m.limit=number("limit",m.limit*factor);
        for (const k of ["kp","ki","kd"]) m[k]=number(k,m[k]/factor);
      }
      const scale=({DJI_M2006:10000,DJI_GM6020_VOLTAGE:25000})[m.model]??16384;
      if ((mode==="raw"?m.limit:m.output_limit)>scale) fail("控制量或 PID 输出限幅不能大于 "+scale);
    } else if (driver==="dm") {
      const max=mode==="DM_MODE_MIT"?m.t_max:mode==="DM_MODE_VELOCITY"?m.v_max:m.p_max;
      if (m.limit>max || m.speed_limit>m.v_max || m.current_limit>m.i_max ||
          (mode==="DM_MODE_EMIT" && m.speed_limit>655.35)) fail("超过达妙驱动的配置量程");
    } else if (driver==="dm_group") {
      if ((m.output_limit??m.limit)>m.full_current_a*m.gear_ratio*m.torque_per_amp)
        fail("力矩上限超出配置满量程");
    } else {
      const small=m.model==="HT_4530", torque=small?2:6, speed=(small?40:50)*2*Math.PI/60;
      const max=({HT_BRAKE:0,HT_VELOCITY:speed,HT_TORQUE:torque})[mode]??32760*2*Math.PI/10000;
      if (m.limit>max || m.speed_limit>speed || m.torque_limit>torque) fail("超过高擎型号的量程");
    }
    return m;
  }

  function address(m) {
    const {bus,driver,id:n}=m, r=rules[driver];
    let tx_id,rx_id,tx_extended=false,rx_extended=[false],query_id=null,family=null,slot=null;
    if (driver==="dji" || driver==="dm_group") {
      family=driver==="dm_group"?"dm_group":!gm(m)?"c6":
        m.model.endsWith("CURRENT")?"gimbal_current":"gimbal_voltage";
      tx_id=(r.tx||r[family])[Math.floor((n-1)/4)];
      rx_id=(r.rx_base??r.feedback[gm(m)?1:0])+n;
      slot=(n-1)%4;
    } else if (driver==="dm") {
      tx_id=n+r.offset[m.mode]; rx_id=m.master_id; query_id=r.query;
    } else {
      tx_extended=m.protocol==="HT_S2";
      tx_id=(tx_extended?r.s2_tx:0)|n;
      rx_id=(tx_extended?r.s2_rx:0)|(n<<r.rx_shift);
      rx_extended=rx_id>0x7ff?[true]:[false,true];
      if (!tx_extended) query_id=r.sdk_query|n;
    }
    return {bus,tx_id,rx_id,tx_extended,rx_extended,query_id,family,slot};
  }

  function deployment(key,raw,motors) {
    const spec=manifest.deployment[key], values={};
    const legacy=key==="remote"?manifest.deployment.legacy_remote:{};
    const fields={...spec,...legacy};
    if (!obj(raw)) fail("请检查配置字段");
    const layout=own(raw,"layout")?raw.layout:"omni4";
    const {layouts,wheel_geometry}=manifest.deployment;
    if (key==="chassis" && own(raw,"layout")) {
      if (typeof layout!=="string" || !own(layouts,layout)) fail("未知底盘布局");
      values.layout=layout;
      Object.assign(fields, layouts[layout].fields);
    }
    if (Object.keys(raw).some(k=>!own(fields,k) && !(key==="chassis" && ["wheels","profile","layout"].includes(k))))
      fail("请检查配置字段");
    if (key==="chassis" && own(raw,"profile")) {
      if (!["default","custom"].includes(raw.profile)) fail("底盘模式须为 default 或 custom");
      values.profile=raw.profile;
    }
    for (const [k,f] of Object.entries(fields)) {
      if (own(legacy,k) && !own(raw,k)) continue;
      const v=own(raw,k)?raw[k]:f.default;
      if (f.type==="channel") {
        if (!Number.isInteger(v) || v<1 || v>16) fail(f.label+" 通道须为 1 至 16");
      } else if (f.type==="direction") {
        if (![1,-1].includes(v)) fail(f.label+" 须为 +1 或 -1");
      } else if (f.type==="boolean") {
        if (typeof v!=="boolean") fail(f.label+" 须为布尔值");
      } else if (!Number.isFinite(v) || v<f.min || v>f.max || (f.type==="integer" && !Number.isInteger(v))) {
        fail(f.label+" 应为 "+f.min+" 至 "+f.max+" 的"+(f.type==="integer"?"整数":"数值"));
      }
      if (!own(legacy,k)) values[k]=v;
    }
    if (key==="remote") {
      const channels=Object.keys(spec).filter(k=>spec[k].type==="channel").map(k=>values[k]);
      if (new Set(channels).size!==channels.length) fail("遥控通道重复，请为各功能分配独立通道");
      if (values.dead_zone>=values.stick_range) fail("死区必须小于摇杆单侧量程");
      return values;
    }
    const count=layouts[layout].count;
    if (!Array.isArray(raw.wheels) || ![3,4].includes(raw.wheels.length) || (count && raw.wheels.length!==count))
      fail("当前布局需要绑定 "+(count || "3 或 4")+" 台速度模式电机");
    if (values.profile==="default" && (layout!=="omni4" || (values.mount_angle_rad??Math.PI/4)!==Math.PI/4))
      fail("原车模式仅支持 π/4 四轮全向，请切换自定义底盘");
    const extra=layout==="custom"?wheel_geometry:{};
    const seen=new Set();
    values.wheels=raw.wheels.map((wheel,i)=>{
      const label="轮 "+(i+1);
      if (!obj(wheel) || Object.keys(wheel).some(k=>!["axis","direction"].includes(k) && !own(extra,k))) fail(label+" 配置无效");
      const {axis,direction=1}=wheel, motor=motors.find(m=>m.name===axis);
      if (!motor) fail(label+" 未绑定有效电机");
      if (seen.has(axis)) fail(label+" 重复绑定 "+axis);
      if (!manifest.deployment.velocity_modes.includes(motor.mode)) fail(label+" 的 "+axis+" 需要速度模式");
      if (![1,-1].includes(direction)) fail(label+" 方向须为 +1 或 -1");
      seen.add(axis);
      const binding={axis,direction};
      for (const [name,f] of Object.entries(extra)) {
        if (name==="radius_mm" && !own(wheel,name)) continue;
        const v=own(wheel,name)?wheel[name]:f.default;
        if (!Number.isFinite(v) || v<f.min || v>f.max)
          fail(label+" "+f.label+" 应为 "+f.min+" 至 "+f.max+" 的数值");
        binding[name]=v;
      }
      return binding;
    });
    geometry.wheelRows(values);
    return values;
  }

  function validate(input) {
    const errors=[], frames=[], used=new Map(), names=new Set(), groups=new Map();
    const result={ok:false,errors,frames,enabled:[],added:[]};
    const legacy=input?.schema_version===1;
    if (!obj(input) || (!legacy && input.schema_version!==manifest.schema_version) ||
        Object.keys(input).some(k=>!["schema_version","project_name","modules","motors","remote","chassis","usb_vofa"].includes(k)))
      errors.push("配置文件格式或版本不正确");
    const {project_name,modules:requested,motors:instances}=input||{};
    if (!match(manifest.project.pattern,project_name) || reserved.test(project_name))
      errors.push("工程名需为非保留名称，字母开头，限 48 位英文、数字、下划线或短横线");
    if (!Array.isArray(requested) || requested.some(k=>typeof k!=="string" || !own(modules,k))
        || !Array.isArray(instances) || instances.length>manifest.project.max_motors) {
      errors.push("请检查模块名称和电机列表，最多 "+manifest.project.max_motors+" 台电机");
      return result;
    }
    const motors=[], enabled=new Set(requested), catalog=Object.keys(modules);
    for (const k of catalog) if (modules[k].required) enabled.add(k);
    instances.forEach((raw,i)=>{
      frames.push(null);
      try {
        const m=normalize(raw,legacy), {bus,driver,name}=m, key=name.toUpperCase();
        motors.push(m);
        enabled.add(driver);
        for (const k of drivers[driver].dependencies?.[m.mode]||[]) enabled.add(k);
        if (!enabled.has("can"+bus.slice(-1))) errors.push(name+" 挂载的 CAN"+bus.slice(-1)+" 未开启");
        if (names.has(key)) fail("实例名重复，生成 C 枚举时不区分大小写");
        names.add(key);
        const a=frames[i]=address(m);
        for (const k of ["tx_id","rx_id"]) if (own(raw,k) && number(k,raw[k])!==a[k])
          fail(k+" 与驱动规定的 "+fmt(a[k])+" 不一致");

        // 同总线、同帧格式、同 ID 下，仅兼容同协议的独立槽位。
        function claim(id,extended,role,family=null,slot=null) {
          const index=[bus,extended,id].join("/");
          const entries=used.get(index)||[];
          for (const prev of entries) {
            const shared=family && family===prev.family;
            if (shared && prev.role===role && prev.slot!==slot) continue;
            const reason=shared?"共享帧槽位重复":family && prev.family?"共享帧协议不兼容":prev.role+"/"+role+" 冲突";
            fail(bus+(extended?" 扩展帧 ":" 标准帧 ")+fmt(id)+" "+reason+"，与 "+prev.name+" 重叠");
          }
          entries.push({name,role,family,slot});
          used.set(index,entries);
        }
        claim(a.tx_id,a.tx_extended,"TX",a.family,a.slot);
        for (const ext of a.rx_extended) claim(a.rx_id,ext,"RX");
        if (a.query_id!==null) claim(a.query_id,driver==="ht","查询","query",m.id);
        if (a.family) {
          const index=bus+"/"+a.tx_id;
          if (!groups.has(index)) groups.set(index,{bus,driver,number:Math.ceil(m.id/4),axes:Array(4).fill(null)});
          groups.get(index).axes[a.slot]=key;
        }
      } catch (err) {
        errors.push("电机 "+(i+1)+" "+(typeof raw?.name==="string"?raw.name:"")+" · "+err.message);
      }
    });
    const setup={};
    if (legacy && ["chassis","remote","hwt101ct"].some(k=>enabled.has(k)))
      errors.push("底盘与遥控模块需要 schema_version 2");
    for (const k of ["chassis","remote"]) {
      if (enabled.has(k) || (k==="remote" && enabled.has("chassis"))) {
        try {
          setup[k]=deployment(k,own(input,k)?input[k]:{},motors);
          if (setup[k].heading) enabled.add("hwt101ct");
        } catch (err) { errors.push(modules[k].label+" · "+err.message); }
      } else if (own(input,k)) errors.push("请启用 "+modules[k].label+" 或移除对应配置");
    }
    if (setup.chassis?.profile==="default" && !errors.length) {
      const spec=manifest.deployment;
      if (["chassis","remote"].some(key=>!setup[key] ||
          Object.entries(spec[key]).some(([k,f])=>setup[key][k]!==f.default))) {
        errors.push("默认底盘需要原车底盘和遥控参数，调整参数请切换自定义底盘");
      } else {
        for (const [index,wheel] of setup.chassis.wheels.entries()) {
          const m=motors.find(m=>m.name===wheel.axis), id=index+1;
          const expected={...spec.wheel_motor,bus:"CAN_BUS_1",id,gear_ratio:drivers.dji.ratios.DJI_M3508};
          if (wheel.direction!==1 || Object.entries(expected).some(([k,v])=>m[k]!==v)) {
            errors.push("默认底盘的轮 "+id+" 需要 CAN1 #"+id+" 和原车 M3508 参数，调整参数请切换自定义底盘");
            break;
          }
        }
      }
    }
    if (enabled.has("usb_vofa")) {
      const raw=own(input,"usb_vofa")?input.usb_vofa:{}, spec=manifest.usb_vofa;
      if (!obj(raw) || Object.keys(raw).some(k=>!["period_ms","channels"].includes(k))) {
        errors.push("请检查 USB VOFA 配置字段");
      } else {
        const period_ms=own(raw,"period_ms")?raw.period_ms:spec.default_period_ms;
        const selected=raw.channels;
        if (!spec.periods_ms.includes(period_ms)) errors.push("请选择有效的 VOFA 发送周期");
        else if (!Array.isArray(selected) || !selected.length || selected.some(k=>typeof k!=="string"))
          errors.push("请至少选择一个 VOFA 信号");
        else {
          const channels=spec.groups.filter(g=>g.source==="heading"?setup.chassis?.heading:setup[g.source])
            .flatMap(g=>Object.keys(g.signals)).filter(k=>selected.includes(k) &&
              (k!=="wheel_4" || setup.chassis?.wheels.length===4));
          if (channels.length!==selected.length)
            errors.push("VOFA 信号重复、未知或缺少对应的遥控器、底盘或航向反馈");
          else setup.usb_vofa={period_ms,channels};
        }
      }
    } else if (own(input,"usb_vofa")) errors.push("请启用 USB VOFA 或移除对应配置");
    for (const k of enabled) {
      if (modules[k].available===false) errors.push(modules[k].reason);
      for (const dep of modules[k].depends) enabled.add(dep);
    }
    result.enabled=catalog.filter(k=>enabled.has(k));
    result.added=result.enabled.filter(k=>!requested.includes(k) && !modules[k].required);
    if (!errors.length) Object.assign(result,{ok:true,migrated:legacy,groups:[...groups.values()],config:{
      schema_version:manifest.schema_version,project_name,modules:catalog.filter(k=>requested.includes(k)),motors,...setup}});
    return result;
  }
  // 与 Jinja2 模板同步，包含注释和换行，方便下载后切换到本地配置器。
  function render(input) {
    const {ok,errors,config,enabled,frames,groups}=validate(input);
    if (!ok) fail(errors.join("\n"));
    const motors=config.motors, all=Object.keys(modules), use=k=>enabled.includes(k);
    const mask=fn=>enabled.reduce((n,k)=>n|fn(modules[k]),0);
    const sources=keys=>[...new Set(keys.flatMap(k=>modules[k].files.filter(p=>p.endsWith(".c"))))].sort();
    const cmake=["# 自动生成。只筛选清单中已知的源文件，保留用户新增的任务与驱动。"];
    const compiled=enabled.flatMap(k=>[k,...(modules[k].libraries||[])]);
    for (const [key,keys] of [["CATALOG",all],["ENABLED",compiled]]) {
      cmake.push("set(APP_"+key+"_SOURCES", ...sources(keys).map(p=>'    "' +p+ '"'),")");
    }
    cmake.push("list(REMOVE_ITEM USER_SOURCES ${APP_CATALOG_SOURCES})",
      "list(APPEND USER_SOURCES ${APP_ENABLED_SOURCES})",
      "target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE DM02_GENERATED=1)");
    if (use("dsp")) {
      const dsp=modules.dsp;
      cmake.push("target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE "+dsp.defines.join(" ")+")",
        'target_include_directories(${CMAKE_PROJECT_NAME} SYSTEM PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/'+dsp.include_dir+'")',
        'target_link_libraries(${CMAKE_PROJECT_NAME} "${CMAKE_CURRENT_SOURCE_DIR}/'+dsp.library+'")');
    }
    const header=[
      "/* 自动生成，修改工程根目录的 project_config.json 后请重新生成。 */",
      "#ifndef DM02_APP_CONFIG_H","#define DM02_APP_CONFIG_H","#define APP_CONFIG_VERSION "+config.schema_version,"",
      ...all.map(k=>"#define APP_USE_"+k.toUpperCase()+" "+Number(use(k))),
      "#define APP_CHASSIS_DEFAULT "+Number(config.chassis?.profile==="default"),
      ...(use("chassis")?["#define APP_CHASSIS_WHEELS "+config.chassis.wheels.length]:[]),
      ...(use("usb_vofa")?["#define APP_VOFA_PERIOD_MS "+config.usb_vofa.period_ms+"u",
        "#define APP_VOFA_COUNT "+config.usb_vofa.channels.length+"u"]:[]),"",
      "/* 位序分别与 can_bus_t、serial_port_t 保持一致。 */",
      "#define APP_CAN_MASK "+mask(s=>s.bus?1<<manifest.buses.indexOf(s.bus):0)+"u",
      "#define APP_SERIAL_MASK "+mask(s=>s.port?1<<s.index:0)+"u",
      "#define APP_MOTOR_COUNT "+motors.length,"#define APP_GROUP_COUNT "+groups.length,
      "#define APP_DJI_PID "+Number(motors.some(m=>m.driver==="dji" && m.mode==="speed")),"",
      "/* 用名字访问轴，不依赖配置中的先后顺序。 */","typedef enum {",
      ...motors.map(m=>"    AXIS_"+m.name.toUpperCase()+","),"    AXIS_COUNT","} motor_axis_t;","","#endif"
    ];
    const code=[
      "/* 自动生成。此处只分配静态实例，不会在上电时解锁或发送控制指令。 */",
      '#include "app_config.h"','#include "drv_serial.h"','#include "tsk_motor.h"',
      ...(use("usb_vofa")?['#include "tsk_usb_vofa.h"']:[]),
      ...(use("remote")?['#include "dvc_remote.h"','#ifndef REMOTE_FIXED_Y',
        '#error "Export a full project for right-Y heading control"','#endif']:[]),
      ...(use("chassis")?['#include "chassis.h"',"#if CHASSIS_CONTROL_VERSION != 2",
        '#error "Export a full project for multi-layout chassis support"',"#endif"]:[]),"",
      "#if DM02_CONFIG_VERSION != APP_CONFIG_VERSION",
      '#error "Use a matching firmware base for output-shaft rad/s"',
      "#endif","#if DM02_PURE_BSP_VERSION != 1",
      '#error "Export a full Pure C project before applying incremental updates"',
      "#endif","",
      ...(use("usb_vofa")?["/* USB JustFloat 通道按原车顺序紧凑排列。 */",
        "const vofa_signal_t usb_vofa_channels[APP_VOFA_COUNT] = {",
        ...config.usb_vofa.channels.map((k,i)=>"    VOFA_SIG_"+k.toUpperCase()+", /* CH"+i+" */"),
        "};",""]:[])
    ];
    const cf=n=>(n!==0 && Math.abs(n)<0.0001 ? n.toExponential().replace(/e-(\d)$/,"e-0$1") :
      Number.isInteger(n)?n+".0":String(n))+"f";
    function pid(m,p="") {
      const val=k=>cf(m[p+k]);
      return `{ .kp = ${val("kp")}, .ki = ${val("ki")}, .kd = ${val("kd")},\n`+
        `        .integral_limit = ${val("integral_limit")}, .output_limit = ${val("output_limit")} }`;
    }
    for (const m of motors) {
      if (m.driver==="dji" && m.mode==="speed") code.push(`static alg_pid_t app_pid_${m.name} = ${pid(m)};`);
      if (m.driver==="dm_group") {
        code.push(`static dm_group_control_t app_ctrl_${m.name} = {`,
          `    .gear_ratio = ${cf(m.gear_ratio)}, .torque_per_amp = ${cf(m.torque_per_amp)},`,
          `    .full_current_a = ${cf(m.full_current_a)},`);
        if (m.mode!=="DM_GROUP_CURRENT") code.push("    .velocity_pid = "+pid(m)+",");
        if (m.mode==="DM_GROUP_POSITION") code.push("    .position_pid = "+pid(m,"pos_")+",");
        code.push("};");
      }
    }
    if (motors.length) code.push("","const motor_config_t motor_configs[AXIS_COUNT] = {");
    motors.forEach((m,i)=>{
      const a=frames[i];
      code.push(`    [AXIS_${m.name.toUpperCase()}] = {`,
        `        .name = "${m.name}", .bus = ${m.bus}, .kind = MOTOR_${m.driver.toUpperCase()},`,
        `        .period_ms = ${m.period_ms??1}, .limit = ${cf(m.limit)},`,
        `        .tx_id = ${fmt(a.tx_id)}u, .rx_id = ${fmt(a.rx_id)}u,`);
      switch (m.driver) {
        case "dji":
          code.push(`        .dji = { .model = ${m.model}, .id = ${m.id}, .gear_ratio = ${cf(m.gear_ratio)} },`);
          if (m.mode==="speed") code.push(`        .speed_pid = &app_pid_${m.name},`);
          break;
        case "dm":
          code.push(`        .dm = { .motor_id = ${m.id}, .master_id = ${fmt(m.master_id)}u, .mode = ${m.mode},`,
            `                .p_max = ${cf(m.p_max)}, .v_max = ${cf(m.v_max)},`,
            `                .t_max = ${cf(m.t_max)}, .i_max = ${cf(m.i_max)} },`);
          break;
        case "dm_group":
          code.push(`        .group_id = ${m.id}, .group_mode = ${m.mode}, .group_ctrl = &app_ctrl_${m.name},`);
          break;
        case "ht":
          code.push(`        .ht = { .model = ${m.model}, .protocol = ${m.protocol}, .id = ${m.id} },`,
            `        .ht_mode = ${m.mode},`);
      }
      for (const k of ["speed_limit","current_limit","torque_limit"])
        if (own(m,k)) code.push("        ."+k+" = "+cf(m[k])+",");
      code.push("    },");
    });
    if (motors.length) code.push("};");
    if (groups.length) {
      code.push("","/* 同一控制帧只发一次，AXIS_COUNT 标记空槽。 */",
        "const motor_group_t motor_groups[APP_GROUP_COUNT] = {");
      for (const g of groups) code.push(
        `    { .bus = ${g.bus}, .kind = MOTOR_${g.driver.toUpperCase()}, .number = ${g.number},`,
        "      .axes = { "+g.axes.map(x=>"AXIS_"+(x||"COUNT")).join(", ")+" } },");
      code.push("};");
    }
    for (const key of ["remote","chassis"]) {
      if (!use(key)) continue;
      code.push("", "const "+key+"_config_t "+key+"_config = {");
      for (const [k,f] of Object.entries(manifest.deployment[key])) {
        const v=config[key][k];
        code.push("    ."+k+" = "+(f.type==="number"?cf(v):v)+",");
      }
      if (key==="chassis") {
        const rows=geometry.wheelRows(config.chassis);
        code.push("    .individual_arms = "+["custom","mecanum4"].includes(config.chassis.layout)+",",
          "    .wheels = {");
        config.chassis.wheels.forEach((w,i)=>{
          const [kx,ky,arm]=rows[i];
          code.push("        { .axis = AXIS_"+w.axis.toUpperCase()+", .direction = "+w.direction+",",
            "          .kx = "+cf(kx)+", .ky = "+cf(ky)+", .arm_mm = "+cf(arm)+", .radius_mm = "+cf(w.radius_mm??0)+" },");
        });
        code.push("    },");
      }
      code.push("};");
    }
    return {
      "project_config.json":JSON.stringify(config,null,2)+"\n",
      "User_File/3_Generated/app_modules.cmake":cmake.join("\n")+"\n",
      "User_File/3_Generated/app_config.h":header.join("\n")+"\n",
      "User_File/3_Generated/app_generated.c":code.join("\n").trimEnd()+"\n"
    };
  }
  return {validate,render};
}
if (typeof module!=="undefined") module.exports=createPages;
