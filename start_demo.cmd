@echo off
setlocal
pushd "%~dp0" || exit /b 1
set "WSLENV=%WSLENV%:W268_SCENE_SEED:ANTHROPIC_BASE_URL:ANTHROPIC_AUTH_TOKEN:ANTHROPIC_API_KEY:ANTHROPIC_DEFAULT_HAIKU_MODEL:ANTHROPIC_DEFAULT_SONNET_MODEL"
set "demo_scene=%~1"
if not defined demo_scene set "demo_scene=qr"
wsl.exe -d Ubuntu-24.04 -e python3 -B serve_session.py "%demo_scene%" --open-browser
set "demo_rc=%errorlevel%"
popd
if not "%demo_rc%"=="0" pause
exit /b %demo_rc%
