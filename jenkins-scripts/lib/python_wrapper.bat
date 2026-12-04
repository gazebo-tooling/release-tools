:: Run python from the pixi bootstrap environment: the Windows agents have no
:: system python. Download pixi and create the environment if no previous
:: build left one.
::
:: Parameters:
::   - the python arguments, e.g. script.py arg1 arg2

setlocal
:: the jenkins-scripts directory, whatever the caller set
for %%I in ("%~dp0..") do set "SCRIPT_DIR=%%~fI"
set win_lib=%SCRIPT_DIR%\lib\windows_library.bat
set LIB_DIR=%SCRIPT_DIR%\lib
call "%LIB_DIR%\windows_env_vars.bat"

set "BOOTSTRAP_PYTHON=%PIXI_BOOTSTRAP_PROJECT_PATH%\.pixi\envs\default\python.exe"
if not exist "%BOOTSTRAP_PYTHON%" (
  call %win_lib% :pixi_installation || exit /b 1
  call %win_lib% :pixi_create_bootstrap_environment || exit /b 1
)
"%BOOTSTRAP_PYTHON%" %*
exit /b %errorlevel%
