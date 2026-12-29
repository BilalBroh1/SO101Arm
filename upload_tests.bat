@echo off
setlocal
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
    echo Run run.bat first to set up Python and save your captures with S.
    pause
    exit /b 1
)
".venv\Scripts\python.exe" upload_tests.py
set "result=%errorlevel%"
pause
exit /b %result%
