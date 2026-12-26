@echo off
cd /d "%~dp0"
echo Flashing the ESP32. If it stays on "Connecting...", hold the BOOT button.
esptool.exe --chip esp32 write-flash 0x0 airpods-beep.bin
echo.
echo If you see "Hash of data verified" above, it worked.
pause
