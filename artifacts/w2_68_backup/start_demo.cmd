@echo off
setlocal
pushd "%~dp0" || exit /b 1
set "WSLENV=%WSLENV%:ANTHROPIC_BASE_URL:ANTHROPIC_AUTH_TOKEN:ANTHROPIC_API_KEY:ANTHROPIC_DEFAULT_HAIKU_MODEL:ANTHROPIC_DEFAULT_SONNET_MODEL"
wsl.exe -d Ubuntu-24.04 -e bash artifacts/w2_67_22/run_integrated.sh stack-only "%~1"
set "demo_rc=%errorlevel%"
popd
exit /b %demo_rc%
