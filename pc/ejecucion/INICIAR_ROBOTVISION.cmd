@echo off
cd /d "%~dp0"
start "RobotVision" "%~dp0RobotVision.exe"
timeout /t 2 /nobreak >nul
start "" "http://localhost:8081"
