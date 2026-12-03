@echo off
setlocal
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0start_mimo.ps1"
set "demo_rc=%errorlevel%"
if not "%demo_rc%"=="0" pause
exit /b %demo_rc%
