@echo off
setlocal
cd /d "%~dp0"
python -c "import PyInstaller, serial, customtkinter" >nul 2>nul
if errorlevel 1 (
  echo 正在安装 EXE 构建依赖...
  python -m pip install pyinstaller -r requirements.txt
  if errorlevel 1 pause & exit /b 1
)
python -m PyInstaller --noconfirm --clean --onefile --windowed --name "金房机器人串口诊断工具" app.py
if errorlevel 1 pause & exit /b 1
echo 已生成 dist\金房机器人串口诊断工具.exe
pause
