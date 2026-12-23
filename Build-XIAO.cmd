@echo off
setlocal
pushd "%~dp0" || exit /b 1
wsl.exe --exec bash firmware/xiao_esp32s3/build.sh --test
set "result=%errorlevel%"
popd
exit /b %result%
