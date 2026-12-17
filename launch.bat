@echo off
rem Launch, booster catch, satellites and ship catch: ./launch.bat [--level easy|normal|hard|realistic]
cd /d "%~dp0"
set viewer=.\viewer.exe
if exist build\Release\viewer.exe set viewer=.\build\Release\viewer.exe
if not exist %viewer% (echo Build it first, see README.md. From a download, extract the whole zip first. & pause & exit /b 1)
start "" %viewer% --launch %*
