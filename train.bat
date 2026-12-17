@echo off
rem Trains the agent. Ctrl+C stops and saves; running it again carries on.
cd /d "%~dp0"
if not exist build\Release\train.exe (
  echo Build it first; see README.md.
  pause
  exit /b 1
)
if not exist policies mkdir policies
if exist policies\agent.policy (
  build\Release\train.exe --resume policies\agent.policy
) else (
  build\Release\train.exe
)
pause
