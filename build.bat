@echo off
rem Builds mt_plugin_aioverhaul.dll + offline unit tests with MSVC 2022,
rem runs unit_tests.exe, and deploys the DLL to MotorTown\Binaries\Win64\plugins\.
setlocal

rem Remove /DAI_DEV_STRESS_TESTER below to strip the Dev Stress Tester completely for release builds!
set "DEV_FLAGS=/DAI_DEV_STRESS_TESTER"

set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
for /f "usebackq delims=" %%i in (`call "%VSWHERE%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -find VC\Auxiliary\Build\vcvars64.bat`) do set "VCVARS=%%i"
if not exist "%VCVARS%" (echo MSVC 2022 C++ tools not found & exit /b 1)
call "%VCVARS%" >nul

cd /d "%~dp0"
if not exist out\obj mkdir out\obj
if not exist out\test_obj mkdir out\test_obj

echo [1/3] Compiling mt_plugin_aioverhaul.dll (%DEV_FLAGS%)...
cl /nologo /O2 /MT /W3 /EHsc /std:c++17 /LD /D_CRT_SECURE_NO_WARNINGS %DEV_FLAGS% ^
   /Iinclude /Isrc ^
   /Fo:out\obj\ ^
   src\plugin_main.cpp src\ue_bridge.cpp src\road_graph.cpp src\offroad_nav.cpp src\suspect_learner.cpp src\pursuit_director.cpp src\police_driver.cpp src\driving_hook.cpp src\canvas_hud.cpp src\dev_stress_tester.cpp src\driving_debugger.cpp src\trace_logger.cpp ^
   /Fe:out\mt_plugin_aioverhaul.dll ^
   /link /NOLOGO user32.lib || exit /b 1

echo [2/3] Compiling and running offline unit_tests.exe...
cl /nologo /O2 /MT /W3 /EHsc /std:c++17 /DAI_UNIT_TEST_BUILD /D_CRT_SECURE_NO_WARNINGS ^
   /Iinclude /Isrc ^
   /Fo:out\test_obj\ ^
   tests\unit_tests.cpp src\driving_hook.cpp src\canvas_hud.cpp src\road_graph.cpp src\offroad_nav.cpp src\suspect_learner.cpp src\pursuit_director.cpp src\police_driver.cpp src\driving_debugger.cpp src\trace_logger.cpp ^
   /Fe:out\unit_tests.exe ^
   /link /NOLOGO user32.lib || exit /b 1

out\unit_tests.exe || (echo unit_tests.exe FAILED & exit /b 1)

echo [3/3] Deploying mt_plugin_aioverhaul.dll to Motor Town plugins...
set "DEST=C:\Program Files (x86)\Steam\steamapps\common\Motor Town\MotorTown\Binaries\Win64\plugins"
if not exist "%DEST%" mkdir "%DEST%"
copy /Y out\mt_plugin_aioverhaul.dll "%DEST%\mt_plugin_aioverhaul.dll" >nul || (
    echo Deploy copy failed ^(is Motor Town currently running?^)
    exit /b 1
)
echo Deployed cleanly to "%DEST%\mt_plugin_aioverhaul.dll"
