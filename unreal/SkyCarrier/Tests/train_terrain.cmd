@echo off
rem Train the survey over relief and evaluate it on held-out courses. An argument sets the number of training runs, 0 only flies the rules.
setlocal
for /f "usebackq delims=" %%i in (`"%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe" -latest -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VS=%%i"
set "PATH=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer;%PATH%"
call "%VS%\VC\Auxiliary\Build\vcvars64.bat" >nul || exit /b 1
set "OUT=%~dp0..\Intermediate\TrainingTerrain"
if not exist "%OUT%" mkdir "%OUT%"
set "SRC=%~dp0..\Source\SkyCarrier"
cl /nologo /std:c++20 /O2 /EHsc /W4 /utf-8 "%~dp0TrainTerrain.cpp" "%SRC%\Tactics.cpp" /Fo"%OUT%\\" /Fe"%OUT%\terrain.exe" || exit /b 1
"%OUT%\terrain.exe" "%OUT%\run" %1 || exit /b 1
type "%OUT%\run\summary.csv"
