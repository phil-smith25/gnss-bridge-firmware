@echo off
rem Builds a standalone Windows executable: dist\gnss_setup.exe
rem Run on a Windows PC with Python 3 installed (PyInstaller can't cross-compile).
cd /d "%~dp0"
python -m venv .venv || exit /b 1
.venv\Scripts\pip install --quiet pyserial pyinstaller || exit /b 1
rem --noconsole so the login-time watcher runs without a window; output goes to the log.
.venv\Scripts\pyinstaller --onefile --noconsole --name gnss_setup --clean --noconfirm gnss_setup.py || exit /b 1
echo Built dist\gnss_setup.exe
