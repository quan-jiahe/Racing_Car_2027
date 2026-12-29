@echo off
setlocal
cd /d "%~dp0"
set "POLICY="
if exist "%~1" set "POLICY=1"
if exist "%~dp0.venv\Scripts\python.exe" (set "PY=%~dp0.venv\Scripts\python.exe" & goto run)
where python >nul 2>nul
if not errorlevel 1 (set "PY=python" & goto run)
where py >nul 2>nul
if not errorlevel 1 (set "PY=py" & goto run)
echo Install Python 3.10-3.12 and requirements.txt first, or open index.html fallback.
pause
exit /b 1
:run
if defined POLICY ("%PY%" -B bridge.py --open --policy "%~1") else ("%PY%" -B bridge.py --open %*)
pause
