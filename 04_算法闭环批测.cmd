@echo off
setlocal
cd /d "%~dp0"
echo Start the Python bridge first and pause the dashboard before running tests.
node simulator/adapter_batch.js %*
pause
