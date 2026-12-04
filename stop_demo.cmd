@echo off
setlocal
pushd "%~dp0" || exit /b 1
wsl.exe -d Ubuntu-24.04 -e bash stop_session.sh
set "demo_rc=%errorlevel%"
popd
exit /b %demo_rc%
