@echo off
rem Unpacks all models from output\packs into glb\MAX, glb\ULTRA, glb\HIGH and glb\MEDIUM.
cd /d "%~dp0"
set "PY=.venv\Scripts\python.exe"
if not exist "%PY%" set "PY=python"
"%PY%" tools\unpack.py
if errorlevel 1 ( echo Unpacking failed, see the message above. & pause & exit /b 1 )
start "" "%~dp0glb"
pause
