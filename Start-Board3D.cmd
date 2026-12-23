@echo off
setlocal
pushd "%~dp0" || exit /b 1
wsl.exe --exec bash firmware/xiao_esp32s3/run_board_lab.sh %*
set "result=%errorlevel%"
popd
exit /b %result%
