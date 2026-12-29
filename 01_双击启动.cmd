@echo off
setlocal
cd /d "%~dp0"
if exist "%~dp0.venv\Scripts\python.exe" (call "%~dp0launch_python.cmd" & exit /b)
if exist "D:\blender\blender-4.0.1\4.0\python\bin\python.exe" (call "%~dp0launch_python.cmd" & exit /b)
where python >nul 2>nul
if not errorlevel 1 (python -c "import ctypes" >nul 2>nul && (call "%~dp0launch_python.cmd" & exit /b))
where py >nul 2>nul
if not errorlevel 1 (py -3 -c "import ctypes" >nul 2>nul && (call "%~dp0launch_python.cmd" & exit /b))
echo Python not found; opening the offline JavaScript compatibility controller.
start "" "%~dp0index.html"
