@echo off
setlocal
cd /d "%~dp0"
python -c "import serial, customtkinter" >nul 2>nul
if errorlevel 1 (
  echo 正在安装上位机依赖...
  python -m pip install -r requirements.txt
  if errorlevel 1 pause & exit /b 1
)
python app.py
if errorlevel 1 pause
