@echo off
cd /d "%~dp0"
docker image inspect test-guidance-lab:local >nul 2>&1
if errorlevel 1 (
  docker compose build sim
  if errorlevel 1 goto fail
)
docker compose up -d --wait --wait-timeout 90
if errorlevel 1 goto fail
echo MLflow http://127.0.0.1:5051
start "" "http://127.0.0.1:8767"
exit /b 0
:fail
echo Check Docker Desktop and the local images listed in runtime/README.md.
pause
exit /b 1
