@echo off
rem Descarga los registros del datalogger por USB. Uso: descargar.bat [COM5] [--borrar]
cd /d "%~dp0.."
"%USERPROFILE%\.platformio\penv\Scripts\python.exe" tools\descargar.py %*
pause
