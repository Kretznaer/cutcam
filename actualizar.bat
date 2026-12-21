@echo off
REM Descarga la ultima version desde el repositorio git y actualiza las dependencias.
setlocal
chcp 65001 >nul
cd /d "%~dp0"
where git >nul 2>nul || (
    echo No se encontro Git. Instala Git para Windows desde https://git-scm.com/download/win
    pause
    exit /b 1
)
git pull --ff-only || goto :error
if exist ".venv\Scripts\python.exe" (
    ".venv\Scripts\python.exe" -m pip install -q -r requirements.txt || goto :error
    ".venv\Scripts\python.exe" aligerar.py
) else (
    call instalar.bat
)
echo CutCAM actualizado.
pause
exit /b 0

:error
echo Hubo un error al actualizar. Revisa los mensajes de arriba.
pause
exit /b 1
