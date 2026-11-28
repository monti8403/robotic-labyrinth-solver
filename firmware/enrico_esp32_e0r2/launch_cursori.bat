@echo off
cd /d "%~dp0\..\.."
start "" ".venv\Scripts\pythonw.exe" "firmware\enrico_esp32_e0r2\Cursori_labirinto.py" COM7
