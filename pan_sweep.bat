@echo off
setlocal
cd /d "%~dp0"
set "PY=%USERPROFILE%\miniforge3\envs\lerobot\python.exe"
if not exist "%PY%" (
    echo Activate your LeRobot environment and run python pan_sweep.py --port COM3
    exit /b 1
)
"%PY%" pan_sweep.py %*
exit /b %errorlevel%
