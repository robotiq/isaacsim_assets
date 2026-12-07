@echo off
rem One command to run the UR5e teleop demo on Windows.
rem
rem Starts Isaac Sim with the scene open and playing, and physx_tick_teleop.py
rem driving the arm from inside Isaac with the keyboard and the mouse. The
rem DualSense and the haptics (contact-force plot, R2 rumble) are Linux only.
rem
rem   run_demo.bat [--gripper GRIPPER] [--physics PHYSICS] [Kit settings]
rem
rem   --gripper, -g   2F85 (default) | 2F140 | HandE | HandE_C10
rem   --physics, -p   Physx_compliant (default) | Physx_parallel_grip |
rem                   Newton_compliant | Newton_parallel_grip
rem   --help, -h      show this help
rem
rem Examples:
rem   run_demo.bat                                          the 2F-85 on PhysX
rem   run_demo.bat --gripper 2F140 --physics Newton_parallel_grip
rem   run_demo.bat -g HandE -p Newton_compliant
rem   run_demo.bat --gripper 2F85 --/app/profilerBackend=cpu
rem
rem The options win over the TELEOP_GRIPPER / TELEOP_PHYSICS environment
rem variables. The Hand-E has one PhysX and one Newton variant, so any Physx_* /
rem Newton_* maps onto those.
rem
rem The other settings in README.md (TELEOP_STROKE, TELEOP_RENDER, ...) are
rem environment variables, read by open_scene.py inside Isaac:
rem   set "TELEOP_STROKE=100" & run_demo.bat -g HandE
rem
rem The physics picks the launcher: Newton_* needs isaac-sim.newton.bat,
rem anything else isaac-sim.bat. Set ISAACSIM_LAUNCHER to override it.
rem
rem ISAACSIM_ROOT defaults to C:\isaacsim, else %USERPROFILE%\isaacsim-6.2.0,
rem else %USERPROFILE%\isaacsim (the first one holding isaac-sim.bat).
rem
rem The MCP extension is loaded when it is found (MCP_EXT_ROOT, default
rem ..\mcp_bridge\isaacsim-mcp-server), so AI agents and scripts can drive the
rem running Isaac.
rem
rem Kit settings (--/a/b=c) are forwarded to Isaac, ahead of --exec, which must
rem stay last.
setlocal EnableExtensions

set "SCRIPT_DIR=%~dp0"
if "%SCRIPT_DIR:~-1%"=="\" set "SCRIPT_DIR=%SCRIPT_DIR:~0,-1%"

set "KIT_ARGS="
:parse
if "%~1"=="" goto :parsed
set "ARG=%~1"
if /i "%ARG%"=="-h" goto :help
if /i "%ARG%"=="--help" goto :help
if /i "%ARG%"=="/?" goto :help
if /i "%ARG%"=="--gripper" goto :opt_gripper
if /i "%ARG%"=="-g" goto :opt_gripper
if /i "%ARG%"=="--physics" goto :opt_physics
if /i "%ARG%"=="-p" goto :opt_physics
if "%ARG:~0,3%"=="--/" goto :opt_kit
echo Error: unknown argument: %ARG% 1>&2
echo Run run_demo.bat --help for the options. 1>&2
exit /b 2

:opt_gripper
if "%~2"=="" goto :missing_value
set "TELEOP_GRIPPER=%~2"
shift & shift & goto :parse

:opt_physics
if "%~2"=="" goto :missing_value
set "TELEOP_PHYSICS=%~2"
shift & shift & goto :parse

:opt_kit
rem cmd splits an unquoted --/a/b=c at the "=", so the value arrives as the
rem next argument: join them back. A quoted "--/a/b=c" arrives whole, and the
rem argument after it, if any, is an option starting with "-".
set "NEXT=%~2"
if not defined NEXT goto :kit_whole
if "%NEXT:~0,1%"=="-" goto :kit_whole
set KIT_ARGS=%KIT_ARGS% "%ARG%=%NEXT%"
shift & shift & goto :parse
:kit_whole
set KIT_ARGS=%KIT_ARGS% "%ARG%"
shift & goto :parse

:missing_value
echo Error: %ARG% needs a value. Run run_demo.bat --help for the options. 1>&2
exit /b 2

:parsed

rem Isaac Sim install: the first candidate that holds isaac-sim.bat.
if not defined ISAACSIM_ROOT (
  for %%D in ("C:\isaacsim" "%USERPROFILE%\isaacsim-6.2.0" "%USERPROFILE%\isaacsim") do (
    if not defined ISAACSIM_ROOT if exist "%%~D\isaac-sim.bat" set "ISAACSIM_ROOT=%%~D"
  )
)
if not defined ISAACSIM_ROOT set "ISAACSIM_ROOT=C:\isaacsim"

if not defined TELEOP_GRIPPER set "TELEOP_GRIPPER=2F85"
if not defined TELEOP_PHYSICS set "TELEOP_PHYSICS=Physx_compliant"

rem Check the variant names (a typo would otherwise silently pick nothing) and
rem fix their case, which USD variant names are sensitive to.
set "FOUND="
for %%G in (2F85 2F140 HandE HandE_C10) do if /i "%TELEOP_GRIPPER%"=="%%G" set "FOUND=%%G"
if not defined FOUND (
  echo Error: unknown gripper '%TELEOP_GRIPPER%'. Use 2F85, 2F140, HandE or HandE_C10. 1>&2
  exit /b 2
)
set "TELEOP_GRIPPER=%FOUND%"
set "FOUND="
for %%P in (Physx_compliant Physx_parallel_grip Newton_compliant Newton_parallel_grip) do if /i "%TELEOP_PHYSICS%"=="%%P" set "FOUND=%%P"
if not defined FOUND (
  echo Error: unknown physics '%TELEOP_PHYSICS%'. Use Physx_compliant, Physx_parallel_grip, 1>&2
  echo        Newton_compliant or Newton_parallel_grip. 1>&2
  exit /b 2
)
set "TELEOP_PHYSICS=%FOUND%"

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
call "%LAUNCHER%" %MCP_ARGS% %KIT_ARGS% --exec "%SCRIPT_DIR%\open_scene.py"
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
