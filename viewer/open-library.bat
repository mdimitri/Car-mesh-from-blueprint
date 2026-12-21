@echo off
rem Starts the local server and opens the viewer full screen in Chrome with GPU acceleration.
cd /d "%~dp0"
start "Vehicle library server" /min python serve.py
timeout /t 2 /nobreak >nul
set CHROME="%ProgramFiles%\Google\Chrome\Application\chrome.exe"
if not exist %CHROME% set CHROME="%ProgramFiles(x86)%\Google\Chrome\Application\chrome.exe"
if not exist %CHROME% set CHROME="%LocalAppData%\Google\Chrome\Application\chrome.exe"
start "" %CHROME% --app=http://localhost:8765/ --start-fullscreen --ignore-gpu-blocklist --enable-gpu-rasterization --enable-zero-copy --use-angle=d3d11
