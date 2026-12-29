@echo off
setlocal
cd /d "%~dp0"
set "POLICY="
if exist "%~1" set "POLICY=1"
if exist "%~dp0.venv\Scripts\python.exe" (set "PY=%~dp0.venv\Scripts\python.exe" & goto run)
if exist "D:\blender\blender-4.0.1\4.0\python\bin\python.exe" (set "PY=D:\blender\blender-4.0.1\4.0\python\bin\python.exe" & goto run)
where python >nul 2>nul
if not errorlevel 1 (set "PY=python" & goto run)
where py >nul 2>nul
if not errorlevel 1 (set "PY=py" & goto run)
echo Python 3 is needed; install Python 3.10+ or open index.html fallback.& pause&exit /b 1
:run
if defined POLICY ("%PY%" -B bridge.py --open --policy "%~1") else ("%PY%" -B bridge.py --open %*)
pause
