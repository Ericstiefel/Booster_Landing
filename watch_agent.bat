@echo off
rem Watch the trained agent fly: ./watch_agent.bat [--level easy|normal|hard|realistic]
cd /d "%~dp0"
if not exist build\Release\viewer.exe (echo Build it first: see README.md & pause & exit /b 1)
start "" build\Release\viewer.exe --agent %*
