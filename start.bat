@echo off
setlocal EnableExtensions
rem ===========================================================================
rem  Car mesh from blueprint - one-click install + start
rem  First run: installs Python (if missing), creates .venv, installs dependencies.
rem  Every run: converts new drawings in input\ to output\*.glb (the fitter),
rem             then opens the vehicle library viewer full screen in Chrome.
rem ===========================================================================
cd /d "%~dp0"
title Car mesh from blueprint

rem ---- 1. find Python (ignore the Microsoft Store stub) ----------------------
set "PY="
py -3 --version >nul 2>&1 && set "PY=py -3"
if not defined PY ( python --version >nul 2>&1 && set "PY=python" )
if not defined PY (
  echo Python not found. Installing Python 3.12 with winget...
  winget install -e --id Python.Python.3.12 --scope user --accept-package-agreements --accept-source-agreements
  if exist "%LocalAppData%\Programs\Python\Python312\python.exe" set PY="%LocalAppData%\Programs\Python\Python312\python.exe"
)
if not defined PY (
  echo.
  echo Could not install Python automatically. Install it from https://www.python.org/downloads/
  echo ^(tick "Add python.exe to PATH"^) and run this file again.
  pause & exit /b 1
)

rem ---- 2. virtual environment + dependencies (only when requirements change) --
if not exist ".venv\Scripts\python.exe" (
  echo Creating virtual environment...
  %PY% -m venv .venv || ( echo venv creation failed & pause & exit /b 1 )
)
set "VPY=%~dp0.venv\Scripts\python.exe"
if exist requirements.txt (
  fc /b requirements.txt .venv\requirements.installed >nul 2>&1
  if errorlevel 1 (
    echo Installing dependencies ^(first run can take a few minutes^)...
    "%VPY%" -m pip install --upgrade pip >nul
    "%VPY%" -m pip install -r requirements.txt || ( echo pip install failed & pause & exit /b 1 )
    copy /y requirements.txt .venv\requirements.installed >nul
  )
)

rem ---- 3. fitter: blueprints in input\ -> meshes in output\ -------------------
if not exist input mkdir input
if not exist output mkdir output
if exist fit.py (
  echo Fitting new drawings from input\ ...
  "%VPY%" fit.py --input input --output output
  if errorlevel 1 echo [warning] the fitter reported errors - see messages above.
) else (
  echo [note] fit.py not found - skipping the fitter step.
)

rem ---- 4. viewer --------------------------------------------------------------
echo Starting viewer...
rem stop any older viewer server still holding the port, so the new code is served
for /f "tokens=5" %%p in ('netstat -aon ^| findstr ":8765 " ^| findstr LISTENING') do taskkill /f /pid %%p >nul 2>&1
start "Vehicle library server" /min "%VPY%" viewer\serve.py output 8765
timeout /t 2 /nobreak >nul
set "CHROME=%ProgramFiles%\Google\Chrome\Application\chrome.exe"
if not exist "%CHROME%" set "CHROME=%ProgramFiles(x86)%\Google\Chrome\Application\chrome.exe"
if not exist "%CHROME%" set "CHROME=%LocalAppData%\Google\Chrome\Application\chrome.exe"
if exist "%CHROME%" (
  rem Windows: make Chrome use the high-performance GPU (RTX) - same as Settings > Display > Graphics > High performance
  reg add "HKCU\Software\Microsoft\DirectX\UserGpuPreferences" /v "%CHROME%" /t REG_SZ /d "GpuPreference=2;" /f >nul 2>&1
  rem own profile = own Chrome process, so the GPU flags apply even if your normal Chrome is already open
  start "" "%CHROME%" --user-data-dir="%LocalAppData%\CarViewerChrome" --no-first-run --app=http://localhost:8765/ --start-fullscreen --ignore-gpu-blocklist --enable-gpu-rasterization --enable-zero-copy --use-angle=d3d11
) else (
  start "" http://localhost:8765/
)
echo.
echo Viewer running at http://localhost:8765/ . Close the "Vehicle library server" window to stop it.
timeout /t 5 >nul
endlocal
