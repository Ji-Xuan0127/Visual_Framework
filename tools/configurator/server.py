"""仅在本机提供配置页面。读写以及编译均由用户显式触发。"""

import argparse
import re
import threading
import time
import webbrowser
from typing import Literal

import uvicorn
from fastapi import FastAPI, Request
from fastapi.responses import FileResponse, JSONResponse
from pydantic import BaseModel, ConfigDict, StrictBool

if __package__:
    from .generator import CONFIG, ROOT, build_project, example_config, generate, load_project, read_config
    from .validation import HERE, MANIFEST, validate
else:  # 直接运行 server.py
    from generator import CONFIG, ROOT, build_project, example_config, generate, load_project, read_config
    from validation import HERE, MANIFEST, validate

app = FastAPI(docs_url=None, redoc_url=None, openapi_url=None)


class Payload(BaseModel):
    model_config = ConfigDict(extra="forbid")


class Project(Payload):
    directory: str


class Generate(Project):
    config: dict
    update: StrictBool = False
    revision: str | None = None


class Build(Project):
    preset: Literal["Debug", "Release"] = "Debug"
    revision: str


def error(text, status=400):
    return JSONResponse({"ok": False, "errors": [text]}, status_code=status)


@app.middleware("http")
async def local_only(request: Request, call_next):
    # 不接受其他站点发起的磁盘写入或编译，也不提供跨域许可。
    headers = request.headers
    host = headers.get("host", "").lower()
    if (not re.fullmatch(r"(localhost|127\.0\.0\.1)(:\d{1,5})?", host)
            or headers.get("origin", "http://" + host) != "http://" + host
            or headers.get("sec-fetch-site") == "cross-site"):
        return error("仅允许从本机配置页面访问", 403)
    if request.method == "POST":
        if headers.get("content-type", "").split(";")[0].strip() != "application/json":
            return error("请求需为 JSON", 415)
        length = headers.get("content-length", "")
        if not length.isdecimal() or len(length) > 8 or int(length) > 1024 * 1024:
            return error("请求长度不正确或超过 1 MiB", 413)
    response = await call_next(request)
    response.headers["Cache-Control"] = "no-store"
    response.headers["X-Frame-Options"] = "DENY"
    response.headers["X-Content-Type-Options"] = "nosniff"
    # 仅独立 STEP 线程需要编译同源 WASM。主页面与 JSON 接口保持原有策略。
    response.headers["Content-Security-Policy"] = (
        "default-src 'none'; script-src 'self' 'wasm-unsafe-eval'; connect-src 'self'"
        if request.url.path == "/step_worker.js" else
        "default-src 'self'; style-src 'self' 'unsafe-inline'; script-src 'self' 'unsafe-inline'; "
        "img-src 'self' data:; object-src 'none'; frame-ancestors 'none'; base-uri 'none'")
    return response


@app.exception_handler(OSError)
@app.exception_handler(ValueError)
async def invalid_request(request: Request, exc):
    return error(str(exc))


@app.get("/")
def page():
    return FileResponse(HERE / "static/index.html", media_type="text/html")


@app.get("/geometry.js")
def geometry_script():
    return FileResponse(HERE / "static/geometry.js", media_type="text/javascript")


@app.get("/workspace.css")
def workspace_style():
    return FileResponse(HERE / "static/workspace.css", media_type="text/css")


@app.get("/workspace.js")
def workspace_script():
    return FileResponse(HERE / "static/workspace.js", media_type="text/javascript")


@app.get("/drawing.js")
def drawing_script():
    return FileResponse(HERE / "static/drawing.js", media_type="text/javascript")


@app.get("/deployment.js")
def deployment_script():
    return FileResponse(HERE / "static/deployment.js", media_type="text/javascript")


@app.get("/step_import.js")
def step_script():
    return FileResponse(HERE / "static/step_import.js", media_type="text/javascript")


@app.get("/step_worker.js")
def step_worker():
    return FileResponse(HERE / "static/step_worker.js", media_type="text/javascript")


@app.get("/occt/{asset}")
def step_asset(asset: Literal["occt-import-js.js", "occt-import-js.wasm", "license.occt.txt",
                              "license.occt-import-js.txt", "NOTICE.txt"]):
    # Windows 注册表中的 .js 类型可能是 text/plain，与 nosniff 冲突。
    media = {"js": "text/javascript", "wasm": "application/wasm", "txt": "text/plain"}
    return FileResponse(HERE / "static/occt" / asset, media_type=media[asset.rsplit(".", 1)[1]])


@app.get("/api/manifest")
def manifest():
    # 示例也走同一套校验，缺少默认配置时仍可新建空白工程或读取其他工程。
    default = None
    try:
        default = validate(read_config(ROOT / CONFIG)).get("config")
    except (ValueError, OSError):
        pass
    try:
        example = example_config()
    except (ValueError, OSError):
        example = None
    return dict(MANIFEST, default_config=default, example_config=example, default_directory=str(ROOT.parent))


@app.post("/api/validate")
def check(config: dict):
    return validate(config)


@app.post("/api/load")
def load(payload: Project):
    return load_project(payload.directory)


@app.post("/api/generate")
def export(payload: Generate):
    return dict(ok=True, **generate(payload.config, payload.directory, update=payload.update,
                                   revision=payload.revision))


@app.post("/api/build")
def build(payload: Build):
    if not payload.revision:
        return error("请先加载或导出工程")
    return build_project(payload.directory, payload.preset, payload.revision)


def main():
    parser = argparse.ArgumentParser(description="RoboForge · DM-MC02 本地配置器")
    parser.add_argument("--port", default=8765, type=int)
    parser.add_argument("--open", action="store_true", help="启动成功后打开浏览器")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("端口范围为 1 到 65535")
    host = "127.0.0.1"
    server = uvicorn.Server(uvicorn.Config(app, host=host, port=args.port, proxy_headers=False))
    if args.open:
        def open_page():
            while not server.started and not server.should_exit:
                time.sleep(0.1)
            if server.started:
                webbrowser.open(f"http://{host}:{args.port}/")
        threading.Thread(target=open_page, daemon=True).start()
    try:
        server.run()
    except KeyboardInterrupt:
        pass  # Windows 下从 start.bat 按 Ctrl+C 退出


if __name__ == "__main__":
    main()
