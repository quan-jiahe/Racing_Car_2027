@echo off
setlocal
cd /d "%~dp0"
if exist ".venv\Scripts\python.exe" goto deps
where py >nul 2>nul
if not errorlevel 1 (py -3.11 -m venv .venv & if exist ".venv\Scripts\python.exe" goto deps)
if not errorlevel 1 (py -3.10 -m venv .venv & if exist ".venv\Scripts\python.exe" goto deps)
where python >nul 2>nul
if not errorlevel 1 (python -m venv .venv & if exist ".venv\Scripts\python.exe" goto deps)
echo Install CPython 3.10-3.12 first. No global packages are changed.
pause
exit /b 1
:deps
".venv\Scripts\python.exe" -m pip install -r requirements.txt
if errorlevel 1 (echo Dependency install failed.&pause&exit /b 1)
echo Python dependencies installed locally. Start 01_*.cmd.
pause
