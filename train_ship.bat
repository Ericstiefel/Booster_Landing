@echo off
rem Trains the ship's agent. Ctrl+C stops and saves; running it again carries on.
cd /d "%~dp0"
if not exist build\Release\train_ship.exe (
  echo Build it first; see README.md.
  pause
  exit /b 1
)
if not exist policies mkdir policies
if exist policies\ship.policy (
  build\Release\train_ship.exe --resume policies\ship.policy
) else (
  build\Release\train_ship.exe
)
pause
