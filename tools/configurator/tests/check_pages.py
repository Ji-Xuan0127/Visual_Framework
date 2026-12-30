"""发布前用 Node 对比浏览器和本地配置器的判定与生成结果。"""

import json
import subprocess
from pathlib import Path

from test_configurator import (CHASSIS, DRIVERS, LEGACY_REMOTE, MINIMAL, MULTI, PURE, PURE_HAL, direct_drive, gen,
                               invalid_deployments, mixed_drive, motor, pure_mixed_drive, validate)
from test_configurator import REVISE
from validation import MANIFEST

cases = [gen.read_config(gen.ROOT / gen.CONFIG), MINIMAL, MULTI, CHASSIS, direct_drive(), mixed_drive(),
         REVISE, dict(REVISE, remote={"swa": 8}), dict(REVISE, motors=list(reversed(REVISE["motors"]))),
         dict(REVISE, motors=[dict(m, limit=2.7266213) for m in REVISE["motors"]]),
         PURE, PURE_HAL, gen.example_config(), pure_mixed_drive(), dict(CHASSIS, modules=["pure", "can1", "chassis"]),
         LEGACY_REMOTE, *invalid_deployments(),
         dict(CHASSIS, chassis={"wheels": CHASSIS["chassis"]["wheels"]}, remote={"swa": 16}),
         dict(MINIMAL, schema_version=1, modules=["can1"], motors=[
             motor("old", "dji", 1, 1, limit=500, kp=2, ki=1.1, kd=0.2),
             motor("other", "dji", 1, 2, model="DJI_M2006")])]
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
