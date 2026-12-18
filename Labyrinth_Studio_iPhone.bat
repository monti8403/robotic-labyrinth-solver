@echo off
cd /d "%~dp0"
".venv\Scripts\python.exe" -m src.main --config config\phone_config.json
if errorlevel 1 (
    echo.
    echo [ERRORE] Il programma si e' chiuso con codice %errorlevel%.
    pause
)
