@echo off
setlocal
cd /d "%~dp0"
if exist ".venv\Scripts\python.exe" goto deps
echo Creating a separate vision environment...
py -3.12 -V >nul 2>&1
if not errorlevel 1 (
    py -3.12 -m venv .venv
    goto deps
)
py -3.11 -V >nul 2>&1
if not errorlevel 1 (
    py -3.11 -m venv .venv
    goto deps
)
if exist "%USERPROFILE%\miniforge3\envs\lerobot\python.exe" (
    "%USERPROFILE%\miniforge3\envs\lerobot\python.exe" -m venv .venv
    goto deps
)
python -m venv .venv

:deps
if not exist ".venv\Scripts\python.exe" (
    echo Please install 64-bit Python 3.12 from python.org and rerun.
    goto failure
)
".venv\Scripts\python.exe" -c "import sys; sys.exit(0 if (3,11) <= sys.version_info[:2] <= (3,13) else 1)"
if errorlevel 1 (
    echo Create .venv using 64-bit Python 3.11, 3.12 or 3.13.
    goto failure
)
".venv\Scripts\python.exe" -m pip install --disable-pip-version-check -r requirements.txt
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
