@echo off
setlocal
cd /d "%~dp0"
set "PYTHONUTF8=1"
set "PIPE_PYTHON_ROOT=D:\Miniforge3\envs\occ"
set "PATH=%PIPE_PYTHON_ROOT%\Library\bin;%PIPE_PYTHON_ROOT%;%PIPE_PYTHON_ROOT%\Scripts;%PATH%"
"%PIPE_PYTHON_ROOT%\python.exe" -m pipe_ui.app
pause
endlocal
