@echo off
setlocal
cd /d "%~dp0"
call "%~dp0scripts\env.bat"
if not defined PPG_PYTHON set "PPG_PYTHON=%~dp0.venv\Scripts\python.exe"
"%PPG_PYTHON%" -c "import scipy.signal, PyQt5, pyqtgraph, serial" >nul 2>&1
if errorlevel 1 goto missing
"%PPG_PYTHON%" "%~dp0tools\monitor\signal_analyzer.py" %*
if not errorlevel 1 exit /b 0
pause
exit /b 1
:missing
echo Run powershell -ExecutionPolicy Bypass -File scripts\setup_monitor.ps1
pause
exit /b 1
