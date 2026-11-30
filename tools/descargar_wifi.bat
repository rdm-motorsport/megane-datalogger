@echo off
rem Descarga por WiFi los registros del datalogger, crea los .vbo y los copia a Google Drive.
rem Uso: descargar_wifi.bat [IP] [--sin-drive] [--todo]   (el ordenador en la WiFi del movil)
cd /d "%~dp0.."
"%USERPROFILE%\.platformio\penv\Scripts\python.exe" tools\descargar_wifi.py %*
pause
