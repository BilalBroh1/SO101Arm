@echo off
setlocal
cd /d "%~dp0"
set "PY=%USERPROFILE%\miniforge3\envs\lerobot\python.exe"
if not exist "%PY%" (
    echo Activate the existing LeRobot environment and run python teach.py %*
    exit /b 1
)
"%PY%" teach.py %*
exit /b %errorlevel%
