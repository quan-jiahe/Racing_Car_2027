@echo off
setlocal
cd /d "%~dp0"
where node >nul 2>nul
if errorlevel 1 (echo Node.js is needed only for tests. Install Node.js or open index.html directly.& pause & exit /b 1)
node simulator/tests.js
if errorlevel 1 (echo TEST FAILED.&pause&exit /b 1)
pause
