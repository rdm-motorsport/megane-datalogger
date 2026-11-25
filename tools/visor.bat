@echo off
rem Abre el visor de vueltas. Uso: visor.bat [carpeta de registros]  (por defecto la ultima)
cd /d "%~dp0.."
"%USERPROFILE%\.platformio\penv\Scripts\python.exe" tools\visor.py %*
if errorlevel 1 pause
