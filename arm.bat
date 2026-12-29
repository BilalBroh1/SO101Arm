@echo off
setlocal
cd /d "%~dp0"
call setup_env.bat
if errorlevel 1 goto failed
".venv\Scripts\python.exe" -m pip install --disable-pip-version-check -r requirements-arm.txt
if errorlevel 1 goto failed
".venv\Scripts\python.exe" milestone02.py %*
set "result=%errorlevel%"
if "%~1"=="" pause
exit /b %result%

:failed
echo Arm setup failed. Check Python and internet access.
pause
exit /b 1
