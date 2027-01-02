@echo off
setlocal
chcp 65001 >nul
set "PYTHONUTF8=1"
pushd "%~dp0" || exit /b 1
set "PY=.venv\Scripts\python.exe"
if exist "%PY%" goto deps
where py >nul 2>&1
if errorlevel 1 (
    python -m venv .venv
) else (
    py -3 -m venv .venv
)
if errorlevel 1 goto failed
:deps
"%PY%" -c "import sys; sys.exit(sys.version_info < (3,10))"
if errorlevel 1 (
    echo Python 3.10 or newer is required.
    goto failed
)
"%PY%" -c "import fastapi, jinja2, uvicorn; from pydantic import BaseModel; assert hasattr(BaseModel, 'model_dump')" >nul 2>&1
if errorlevel 1 (
    "%PY%" -m pip install --disable-pip-version-check -r requirements.txt
    if errorlevel 1 goto failed
)
echo RoboForge · DM-MC02   http://127.0.0.1:8765/   Ctrl+C to stop
set "OPEN=--open"
if /i "%~1"=="--no-browser" set "OPEN="
"%PY%" server.py %OPEN%
if errorlevel 1 goto failed
popd
exit /b 0
:failed
echo Launch failed. Check Python, dependencies and port 8765.
popd
if /i not "%~1"=="--no-browser" pause
exit /b 1
