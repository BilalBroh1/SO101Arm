@echo off
setlocal
cd /d "%~dp0"
if exist ".venv\Scripts\python.exe" goto deps
echo Creating a separate Python environment...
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
    exit /b 1
)
".venv\Scripts\python.exe" -c "import sys; sys.exit(0 if (3,11) <= sys.version_info[:2] <= (3,13) else 1)"
if errorlevel 1 (
    echo Create .venv using 64-bit Python 3.11, 3.12 or 3.13.
    exit /b 1
)
exit /b 0
