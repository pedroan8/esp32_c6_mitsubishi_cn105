@echo off
setlocal
chcp 65001 >nul

rem Usage: flash.bat COM10
rem Set IDF_PS_PROFILE if your ESP-IDF PowerShell profile lives elsewhere.
set "PORT=%~1"
if "%PORT%"=="" (
    echo Usage: %~nx0 ^<COM port^>   e.g. %~nx0 COM10
    exit /b 1
)
if "%IDF_PS_PROFILE%"=="" set "IDF_PS_PROFILE=C:\Espressif\tools\Microsoft.v6.0.1.PowerShell_profile.ps1"

echo ===================================================
echo  Flash ESP32-C6 Mitsubishi CN105 Zigbee Bridge (%PORT%)
echo ===================================================
echo.
echo Hold BOOT, press and release RST, wait one second
echo and release BOOT. Then press any key to flash.
pause

powershell -ExecutionPolicy Bypass -NoProfile -Command ". '%IDF_PS_PROFILE%'; idf.py -p %PORT% -b 115200 flash; exit $LASTEXITCODE"
if errorlevel 1 (
    echo.
    echo ERROR: flashing failed.
    pause
    exit /b 1
)

echo.
echo Flash complete. Press and release RST to boot,
echo then press any key to open the serial monitor.
pause

powershell -ExecutionPolicy Bypass -NoProfile -Command ". '%IDF_PS_PROFILE%'; idf.py -p %PORT% monitor; exit $LASTEXITCODE"
