"""发布前用 Node 对比浏览器和本地配置器的判定与生成结果。"""

import json
import subprocess
from pathlib import Path

from test_configurator import (CHASSIS, DEFAULT_CHASSIS, DRIVERS, LEGACY_REMOTE, MINIMAL, MULTI, PURE, PURE_HAL,
                               direct_drive, gen, invalid_deployments, mixed_drive, motor, pure_mixed_drive, validate,
                               asymmetric_drive, layout_drive, LAYOUTS, VOFA_THREE, with_vofa)
from validation import MANIFEST

cases = [gen.read_config(gen.ROOT / gen.CONFIG), MINIMAL, MULTI, CHASSIS, direct_drive(), mixed_drive(),
         *map(layout_drive, LAYOUTS), asymmetric_drive(), with_vofa(layout_drive("omni3"), VOFA_THREE),
         DEFAULT_CHASSIS, dict(DEFAULT_CHASSIS, remote={"swa": 8}),
         with_vofa(DEFAULT_CHASSIS), with_vofa(CHASSIS, ["wheel_3","vx","left_y"], 20),
         with_vofa(DEFAULT_CHASSIS, ["missed_ticks","drive_state","swa"]),
         with_vofa(dict(MINIMAL, modules=["remote"]), ["drive_state"]),
         with_vofa(direct_drive(), ["vy","wheel_1"]), with_vofa(dict(MINIMAL, modules=["remote"]), ["swa"]),
         with_vofa(DEFAULT_CHASSIS, []), with_vofa(PURE, ["vx"]), with_vofa(DEFAULT_CHASSIS, ["vx","vx"]),
         with_vofa(DEFAULT_CHASSIS, ["vx"], 0), with_vofa(direct_drive(), ["gyro_z"]),
         dict(DEFAULT_CHASSIS, motors=list(reversed(DEFAULT_CHASSIS["motors"]))),
         dict(CHASSIS, chassis=dict(CHASSIS["chassis"], profile="custom")),
         dict(DEFAULT_CHASSIS, motors=[dict(m, limit=2.7266213) for m in DEFAULT_CHASSIS["motors"]]),
         PURE, PURE_HAL, gen.example_config(), pure_mixed_drive(), dict(CHASSIS, modules=["pure", "can1", "chassis"]),
         LEGACY_REMOTE, *invalid_deployments(),
         dict(CHASSIS, chassis={"wheels": CHASSIS["chassis"]["wheels"]}, remote={"swa": 16}),
         dict(MINIMAL, schema_version=1, modules=["can1"], motors=[
             motor("old", "dji", 1, 1, limit=500, kp=2, ki=1.1, kd=0.2),
             motor("other", "dji", 1, 2, model="DJI_M2006")])]
cases.extend([
    dict(DEFAULT_CHASSIS, chassis=dict(DEFAULT_CHASSIS["chassis"], wheel_radius_mm=80,
                                       wheel_distance_mm=320, v_max_m_s=1.2, heading=False)),
    dict(DEFAULT_CHASSIS, remote=dict(DEFAULT_CHASSIS["remote"], angle_scale=230)),
    dict(DEFAULT_CHASSIS, remote=dict(DEFAULT_CHASSIS["remote"], left_x_mid=1010)),
])
for change in ({"ki": 0}, {"kd": 1}, {"gear_ratio": 10}, {"id": 5}, {"id": 2}, {"kp": 500}):
    cases.append(dict(DEFAULT_CHASSIS, motors=[dict(DEFAULT_CHASSIS["motors"][0], **change),
                                               *DEFAULT_CHASSIS["motors"][1:]]))
for driver, spec in DRIVERS.items():
    for mode in spec["modes"]:
        for model in spec.get("models", [None]):
            for protocol in spec.get("protocols", [None]):
                params = {k: v for k, v in dict(mode=mode, model=model, protocol=protocol).items() if v}
                axis = motor("sample", driver, 2, "0x02", **params)
                cases.append(dict(MINIMAL, modules=["can2"], motors=[axis]))
for key in MANIFEST["modules"]:
    cases.append(dict(MINIMAL, modules=[key]))
a = motor("speed", "dji", 1, 1)
for instances in ([a, dict(a, name="other")], [a, dict(a, id=2)], [dict(a, id=0)],
                  [a, motor("b", "ht", 1, 2, protocol="HT_SDK_217")],
                  [a, motor("b", "dm", 1, 1, master_id=0x201)],
                  [a, motor("b", "dm", 2, 1)], [dict(a, kp=0.00001)],
                  [dict(a, name="x;")], [dict(a, mode="__proto__")],
                  [dict(a, tx_id=3)], [dict(a, model="DJI_GM6020_CURRENT", id=8)]):
    cases.append(dict(MINIMAL, modules=["can1"], motors=instances))
for bad in (None, [], {}, dict(MINIMAL, project_name=".."), dict(MINIMAL, modules=["constructor"])):
    cases.append(bad)

runner = """
const {manifest,cases}=JSON.parse(require("fs").readFileSync(0,"utf8"));
const api=require("./engine.js")(manifest);
// 直接调用配置面板绑定的事件，检查分组、单项和周期都能写回配置。
const assert=require("node:assert/strict");
const src=["drawing","deployment","workspace"].map(name=>
  require("node:fs").readFileSync("../static/"+name+".js","utf8")).join("\\n");
const cfg=require("../examples/RC_Chassis.json");
const nodes={}, $=id=>nodes[id]??={querySelector:()=>null};
function choose(k,on) {
  cfg.modules=on?[...new Set([...cfg.modules,k])]:cfg.modules.filter(m=>m!==k);
}
const geometry=require("../static/geometry.js");
const ui=Function("manifest","cfg","$","choose","change","esc","ChassisGeometry","fillDefaults",
  src+"\\nreturn {wireVofa,renderVofa,layoutConfig,bindLayout,fourthWheel,layoutThumbnail,chassisDrawing,showPrecision}")(
    manifest,cfg,$,choose,()=>{},String,geometry,m=>m);
// 预览全部布局不写回工程。各轮定位入口与轮数一致，缩略图和大图中没有失效坐标。
const initial=JSON.stringify(cfg);
for (const key of ["default","omni4","mecanum4","omni3","custom4","custom3"]) {
  const count=key.endsWith("3")?3:4;
  const preview=ui.layoutConfig(null,key,cfg.chassis.wheels.slice(0,count));
  const small=ui.layoutThumbnail(key), plan=ui.chassisDrawing(preview);
  assert(!/NaN|undefined|Infinity/.test(small+plan));
  assert.equal((plan.match(/data-position=/g)||[]).length,count);
}
assert.equal(JSON.stringify(cfg),initial);
const angle={valueAsNumber:Math.PI/4,value:String(Math.PI/4),parentElement:{dataset:{}}};
ui.showPrecision(angle);
assert.equal(angle.parentElement.dataset.short,"0.785398");
assert.equal(Number(angle.value),Math.PI/4);
ui.wireVofa();
ui.renderVofa();
assert(!$("enableVofa").disabled && $("vofaOptions").hidden);
const toggle=checked=>$("enableVofa").onchange({target:{checked}});
const click=dataset=>$("vofaOptions").onclick({target:{closest:()=>({dataset})}});
toggle(true);
assert(api.validate(cfg).ok && cfg.usb_vofa.channels.length===22);
click({only:"2"});
assert.deepEqual(cfg.usb_vofa.channels,["wheel_1","wheel_2","wheel_3","wheel_4"]);
$("vofaGroups").onchange({target:{dataset:{signal:"vx"},checked:true}});
$("vofaPeriod").onchange({target:{value:"20"}});
assert.deepEqual(api.validate(cfg).config.usb_vofa,
  {channels:["vx","wheel_1","wheel_2","wheel_3","wheel_4"],period_ms:20});
assert($("vofaSummary").textContent.includes("50 Hz") && $("vofaGroups").innerHTML.includes("CH4"));
click({signals:"clear"});
assert(!api.validate(cfg).ok);
click({signals:"all"});
assert(api.validate(cfg).ok && cfg.usb_vofa.channels.length===24);
assert.deepEqual(cfg.usb_vofa.channels.slice(-2),["drive_state","missed_ticks"]);
toggle(false);
assert(!cfg.usb_vofa && !cfg.modules.includes("usb_vofa") && api.validate(cfg).ok);
// 三轮只上报真实轮速，切回四轮时不自动接管其他同号电机。
toggle(true);
ui.bindLayout(cfg,"omni3",cfg.chassis.wheels.slice(0,3));
assert(api.validate(cfg).ok && cfg.usb_vofa.channels.length===21);
toggle(false);
toggle(true);
assert(api.validate(cfg).ok && cfg.usb_vofa.channels.length===21);
click({only:"2"});
assert.deepEqual(cfg.usb_vofa.channels,["wheel_1","wheel_2","wheel_3"]);
click({signals:"all"});
assert(api.validate(cfg).ok && cfg.usb_vofa.channels.length===23);
assert.equal(ui.fourthWheel(cfg,cfg.chassis.wheels),"wheel_4");
cfg.motors[3].name="other";
assert.equal(ui.fourthWheel(cfg,cfg.chassis.wheels),"");
cfg.motors.pop();
const fourth=ui.fourthWheel(cfg,cfg.chassis.wheels);
assert.equal(fourth,"wheel_4");
const four=[...cfg.chassis.wheels,{axis:fourth,direction:1}];
// 展开预设后各轮的速度投影不变，大角度三轮也能转为合法的独立轮位。
cfg.chassis.mount_angle_rad=5.9;
const tri=ui.layoutConfig(cfg.chassis,"custom3",cfg.chassis.wheels);
assert(api.validate({...cfg,chassis:tri}).ok);
const mec=ui.layoutConfig(cfg.chassis,"mecanum4",four);
const independent=ui.layoutConfig(mec,"custom4",four);
assert.deepEqual(geometry.wheelRows(independent),geometry.wheelRows(mec));
independent.wheels[0].radius_mm=88;
const reduced=ui.layoutConfig(independent,"custom3",four.slice(0,3));
assert.deepEqual(reduced.wheels,independent.wheels.slice(0,3));
process.stdout.write(JSON.stringify(cases.map(item=>{
  const report=api.validate(item);
  return [report,report.ok ? api.render(item) : null];
})));
"""
run = subprocess.run(["node", "-e", runner], input=json.dumps(dict(manifest=MANIFEST, cases=cases)),
                     text=True, encoding="utf-8", capture_output=True, cwd=Path(__file__).resolve().parents[1] / "pages")
assert run.returncode == 0, run.stderr
for case, (web, files) in zip(cases, json.loads(run.stdout), strict=True):
    local = validate(case)
    assert local["ok"] == web["ok"], (case, web, local)
    if local["ok"]:
        assert web == local, (case, web, local)
        expected = {p.as_posix(): b.decode() for p, b in gen.render(case).items()}
        assert set(files) == set(expected)
        for path, content in files.items():
            if path == "project_config.json":
                # 科学计数法与十进制是等价的 JSON 数值，固件文件仍逐字节核验。
                assert json.loads(content) == json.loads(expected[path]), case
            else:
                assert content == expected[path], (case, path, content, expected[path])
print(len(cases), "browser / Python checks passed")
