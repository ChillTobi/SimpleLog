@echo off
cd /d "%~dp0"
if exist ".venv\Scripts\python.exe" (
    call .venv\Scripts\activate.bat
    python SimpleLog.py %*
) else (
    echo [info] .venv not found - using the system Python. Create it with: python build.py --venv
    python SimpleLog.py %*
)
