@echo off
cd /d "%~dp0"
python ui\server.py
if errorlevel 1 (
    echo.
    echo [ERROR] Failed to start UI. Please check Python 3 and raytracer.exe.
    pause
)
