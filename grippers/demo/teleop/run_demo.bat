@echo off
rem One command to run the UR5e teleop demo on Windows. No ROS.
rem
rem Starts Isaac Sim with the scene open and playing, and physx_tick_teleop.py
rem driving the arm from inside Isaac with the keyboard and the mouse. The
rem DualSense and the haptics (contact-force plot, R2 rumble) are Linux only.
rem
rem   run_demo.bat                                 start the demo (2F-85, PhysX)
rem   run_demo.bat --help                          show this help
rem
rem   set "TELEOP_GRIPPER=2F140" & run_demo.bat      the 2F-140 (default 2F85)
rem   set "TELEOP_GRIPPER=HandE" & run_demo.bat      the Hand-E
rem   set "TELEOP_GRIPPER=HandE_C10" & run_demo.bat  the Hand-E C10
rem   set "TELEOP_PHYSICS=Newton_compliant" & run_demo.bat
rem   set "TELEOP_SENSORSIM=EffectiveResponse" & run_demo.bat
rem   set "ISAACSIM_ROOT=D:\isaacsim" & run_demo.bat
rem
rem The other settings in README.md (TELEOP_STROKE, TELEOP_RENDER, ...) are
rem set the same way; open_scene.py reads them inside Isaac.
rem
rem TELEOP_PHYSICS picks the launcher: Newton_* needs isaac-sim.newton.bat,
rem anything else isaac-sim.bat. Set ISAACSIM_LAUNCHER to override it.
rem
rem ISAACSIM_ROOT defaults to C:\isaacsim, else %USERPROFILE%\isaacsim-6.2.0,
rem else %USERPROFILE%\isaacsim (the first one holding isaac-sim.bat).
rem
rem The MCP extension is loaded when it is found (MCP_EXT_ROOT, default
rem ..\mcp_bridge\isaacsim-mcp-server), so AI agents and scripts can drive the
rem running Isaac.
rem
rem Extra arguments are forwarded to Isaac (e.g. Kit settings like
rem --/app/profilerBackend=cpu). They land ahead of --exec, which must stay last.
setlocal EnableExtensions

set "SCRIPT_DIR=%~dp0"
if "%SCRIPT_DIR:~-1%"=="\" set "SCRIPT_DIR=%SCRIPT_DIR:~0,-1%"

if /i "%~1"=="-h" goto :help
if /i "%~1"=="--help" goto :help
if /i "%~1"=="/?" goto :help

rem Isaac Sim install: the first candidate that holds isaac-sim.bat.
if not defined ISAACSIM_ROOT (
  for %%D in ("C:\isaacsim" "%USERPROFILE%\isaacsim-6.2.0" "%USERPROFILE%\isaacsim") do (
    if not defined ISAACSIM_ROOT if exist "%%~D\isaac-sim.bat" set "ISAACSIM_ROOT=%%~D"
  )
)
if not defined ISAACSIM_ROOT set "ISAACSIM_ROOT=C:\isaacsim"

if not defined TELEOP_GRIPPER set "TELEOP_GRIPPER=2F85"
if not defined TELEOP_PHYSICS set "TELEOP_PHYSICS=Physx_compliant"

rem The Physics variant and the physics engine are two halves of one choice:
rem Newton_* only simulates under the Newton experience.
set "VARIANT_LAUNCHER=isaac-sim.bat"
if /i "%TELEOP_PHYSICS:~0,7%"=="Newton_" set "VARIANT_LAUNCHER=isaac-sim.newton.bat"
if defined ISAACSIM_LAUNCHER (
  set "LAUNCHER_SRC=explicit"
) else (
  set "ISAACSIM_LAUNCHER=%VARIANT_LAUNCHER%"
  set "LAUNCHER_SRC=from Physics '%TELEOP_PHYSICS%'"
)
set "LAUNCHER=%ISAACSIM_ROOT%\%ISAACSIM_LAUNCHER%"

if not exist "%LAUNCHER%" (
  echo Error: Isaac Sim launcher not found at: %LAUNCHER% 1>&2
  echo Set ISAACSIM_ROOT to your Isaac Sim install directory. 1>&2
  exit /b 1
)

rem The gamepad is read from Linux's /dev/input/js0, so on Windows the teleop
rem always uses the keyboard and the mouse.
set "TELEOP_INPUT=keyboard"
set "TELEOP_DIR=%SCRIPT_DIR%"
set "TELEOP_TICK=1"

if not defined MCP_EXT_ROOT set "MCP_EXT_ROOT=%SCRIPT_DIR%\..\mcp_bridge\isaacsim-mcp-server"
set "MCP_ARGS="
if exist "%MCP_EXT_ROOT%\isaac.sim.mcp_extension\" (
  set MCP_ARGS=--ext-folder "%MCP_EXT_ROOT%" --enable isaac.sim.mcp_extension
)

echo Isaac Sim:  %LAUNCHER%  (%LAUNCHER_SRC%)
echo Gripper:    %TELEOP_GRIPPER%
echo Physics:    %TELEOP_PHYSICS%
echo Input:      keyboard + mouse
echo Scene:      %SCRIPT_DIR%\ur5robot_with_2F-85.usda
if defined MCP_ARGS (
  echo MCP ext:    %MCP_EXT_ROOT%
) else (
  echo MCP ext:    not found ^(optional^)
)
if /i "%TELEOP_PHYSICS:~0,7%"=="Newton_" (
  if /i not "%ISAACSIM_LAUNCHER%"=="isaac-sim.newton.bat" (
    echo Note:       Physics '%TELEOP_PHYSICS%' with a launcher that is not the Newton
    echo            experience -- the gripper will not simulate.
  )
)
echo.
echo Starting Isaac Sim -- the first start takes 1-3 minutes. Wait for
echo "[physx-autostart] ready." in the console, click in the viewport and drive.
echo Close Isaac Sim to stop the demo.
echo.

rem --exec is greedy, so it goes last.
call "%LAUNCHER%" %MCP_ARGS% %* --exec "%SCRIPT_DIR%\open_scene.py"
exit /b %ERRORLEVEL%

:help
for /f "usebackq tokens=* delims=" %%L in ("%~f0") do (
  set "LINE=%%L"
  setlocal EnableDelayedExpansion
  if /i "!LINE:~0,3!"=="rem" (
    echo(!LINE:~4!
  ) else if /i not "!LINE:~0,5!"=="@echo" (
    endlocal & goto :eof
  )
  endlocal
)
goto :eof
