@echo off
chcp 65001 >nul
setlocal
cd /d "%~dp0"
title JINGFANG UART V2 Stress Test

python -c "import serial" >nul 2>nul
if errorlevel 1 goto install_pyserial
goto start_test

:install_pyserial
echo pyserial is missing. Installing it now...
python -m pip install "pyserial>=3.5,<4"
if errorlevel 1 goto install_failed

:start_test
echo.
echo This test sends ZERO velocity only and never enables motor motion.
echo Default load: 500 Hz. Press Q, Esc, or Ctrl+C to stop at any time.
echo Close the GUI, ROS bridge, IDE monitor, and other serial tools first.
echo.
python uart_stress_test.py %*
set "TEST_EXIT=%ERRORLEVEL%"
echo.
if "%TEST_EXIT%"=="0" goto test_ok
echo Test returned error code %TEST_EXIT%. Keep the statistics above.
goto finish

:test_ok
echo Test finished normally.
goto finish

:install_failed
set "TEST_EXIT=2"
echo Failed to install pyserial.

:finish
pause
exit /b %TEST_EXIT%
