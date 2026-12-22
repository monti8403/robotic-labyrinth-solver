@echo off
title Labyrinth Solver - setup
cd /d "%~dp0"
set "PY=.venv\Scripts\python.exe"

if exist "%PY%" goto packages
echo First start: preparing the program. This takes a few minutes.
where py >nul 2>nul && (py -3 -m venv .venv) || (python -m venv .venv)
if not exist "%PY%" (
    echo.
    echo Python was not found. Install Python 3.10 or newer from python.org and try again.
    pause
    exit /b 1
)

:packages
fc /b requirements.txt .venv\installed.txt >nul 2>nul
if not errorlevel 1 goto run
echo Installing the required packages...
"%PY%" -m pip install --disable-pip-version-check -q -r requirements.txt
if errorlevel 1 (
    echo.
    echo The packages could not be installed. Check the internet connection and try again.
    pause
    exit /b 1
)
copy /y requirements.txt .venv\installed.txt >nul

:run
rem pythonw has no console: this window closes and only the program stays open.
start "" ".venv\Scripts\pythonw.exe" -m src.main --config config\phone_config.json %*
