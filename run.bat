@echo off
setlocal
cd /d "%~dp0"
call setup_env.bat
if errorlevel 1 goto failure
".venv\Scripts\python.exe" -m pip install --disable-pip-version-check -r requirements-vision.txt
if errorlevel 1 goto failure
".venv\Scripts\python.exe" milestone01.py %*
if errorlevel 2 goto invalid
if errorlevel 1 goto failure
exit /b 0

:invalid
echo Check the grid and the saved capture in outputs.
pause
exit /b 2

:failure
echo Vision startup failed. See README.md for troubleshooting.
pause
exit /b 1
