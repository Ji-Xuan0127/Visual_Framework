"""生成 GitHub Pages 的静态站点，固件底座与网页共用同一次提交。"""

import argparse
import base64
import hashlib
import json
import shutil
import sys
import tempfile
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import generator as gen
from validation import MANIFEST

HERE = Path(__file__).resolve().parent
OUTPUT = gen.ROOT / "build" / "pages"
FFLATE = gen.ROOT / "build" / "pages-check" / "node_modules" / "fflate"


def build(offline=False):
    OUTPUT.mkdir(parents=True, exist_ok=True)
    if any(OUTPUT.iterdir()):
        raise SystemExit("请使用空的 build/pages 目录，避免发布无关文件")
    lib = (FFLATE / "umd/index.js").read_bytes()
    if hashlib.sha256(lib).hexdigest() != "c3b34f2e9f5e74d4d7d64e01cac7a0c01954c6c406414d42185c7b53d6875ddf":
        raise SystemExit("请在 build/pages-check 下安装 fflate@0.8.2")
    license_text = (FFLATE / "LICENSE").read_text(encoding="utf-8")
    (OUTPUT / "fflate.js").write_bytes(("/*\n" + license_text + "\n*/\n").encode() + lib)
    worker = gen.HERE / "static/step_worker.js"
    cad = gen.HERE / "static/occt"
    shutil.copyfile(worker, OUTPUT / worker.name)
    (OUTPUT / "occt").mkdir()
    for name in ("occt-import-js.js", "occt-import-js.wasm", "license.occt-import-js.txt",
                 "license.occt.txt", "NOTICE.txt"):
        shutil.copyfile(cad / name, OUTPUT / "occt" / name)
    config = gen.validate(gen.read_config(gen.ROOT / gen.CONFIG))["config"]
    archive = OUTPUT / "firmware.zip"
    # 直接复用本地导出的白名单和排除规则。低层文件按原样归档。
    with tempfile.TemporaryDirectory(prefix="dm02-pages-") as tmp:
        project = Path(gen.generate(config, Path(tmp).resolve())["directory"])
        with ZipFile(archive, "w", compression=ZIP_DEFLATED) as z:
            for path in sorted(project.rglob("*")):
                rel = path.relative_to(project)
                if path.is_file() and rel not in gen.MANAGED:
                    z.write(path, rel.as_posix())
    sha = hashlib.sha256(archive.read_bytes()).hexdigest()
    data = dict(MANIFEST, default_config=config, example_config=gen.example_config(), default_directory="",
                archive="firmware.zip?v=" + sha[:12], sha256=sha)
    payload = json.dumps(data, ensure_ascii=False).replace("<", "\\u003c")
    scripts = [f'<script type="application/json" id="pages-data">{payload}</script>',
               '<script src="fflate.js"></script>']
    for name in ("engine.js", "browser.js"):
        scripts.append("<script>\n" + (HERE / name).read_text(encoding="utf-8") + "\n</script>")
    html = (gen.HERE / "static/index.html").read_text(encoding="utf-8")
    assert html.count("<!-- PAGES_ASSETS -->") == 1
    html = html.replace("<!-- PAGES_ASSETS -->", "\n".join(scripts))
    style = (gen.HERE / "static/workspace.css").read_text(encoding="utf-8")
    html = html.replace('<link rel="stylesheet" href="/workspace.css">', "<style>\n" + style + "\n</style>")
    for script in ("geometry.js", "drawing.js", "step_import.js", "deployment.js", "workspace.js"):
        assert html.count(f'<script src="/{script}"></script>') == 1
        ui = (gen.HERE / "static" / script).read_text(encoding="utf-8")
        html = html.replace(f'<script src="/{script}"></script>', "<script>\n" + ui + "\n</script>")
    (OUTPUT / "index.html").write_text(html, encoding="utf-8", newline="\n")
    if offline:
        # 固件包和压缩库内嵌在同一文件，下载时仍经过浏览器版相同的 SHA-256 校验。
        data["archive"] = "data:application/zip;base64," + base64.b64encode(archive.read_bytes()).decode("ascii")
        local = html.replace(payload, json.dumps(data, ensure_ascii=False).replace("<", "\\u003c"), 1)
        local = local.replace('<script src="fflate.js"></script>',
                              "<script>\n" + (OUTPUT / "fflate.js").read_text(encoding="utf-8") + "\n</script>")
        local = local.replace("配置仅在浏览器内处理", "离线版 · 配置仅在浏览器内处理")
        # file:// 无法直接启动同目录线程，连同解析器和许可一起内嵌，选文件时再启动。
        notices = "\n".join(p.read_text(encoding="utf-8") for p in sorted((OUTPUT / "occt").glob("*.txt")))
        wasm = base64.b64encode((cad / "occt-import-js.wasm").read_bytes()).decode("ascii")
        source = (f"/*\n{notices}\n*/\n" + (cad / "occt-import-js.js").read_text(encoding="utf-8")
                  + f'\nself.stepWasm="{wasm}";\n' + worker.read_text(encoding="utf-8"))
        assert "</script" not in source.lower()
        local = local.replace("</body>", '<script type="text/plain" id="stepWorkerSource">\n'
                              + source + "\n</script>\n</body>", 1)
        (OUTPUT / "DM02_Pure_Configurator.html").write_text(local, encoding="utf-8", newline="\n")
    print("Pages", OUTPUT, "firmware.zip", archive.stat().st_size, sha)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--offline", action="store_true", help="同时生成内嵌固件底座和压缩库的单文件配置器")
    build(offline=parser.parse_args().offline)
