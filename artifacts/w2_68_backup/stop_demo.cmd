@echo off
setlocal
pushd "%~dp0" || exit /b 1
wsl.exe -d Ubuntu-24.04 -e bash artifacts/w2_67_22/request_stop.sh
set "demo_rc=%errorlevel%"
popd
exit /b %demo_rc%
