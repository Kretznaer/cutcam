@echo off
REM Instalador de CutCAM para Windows 10/11
REM Uso: doble clic en instalar.bat (o ejecutarlo desde una terminal en esta carpeta)
setlocal
chcp 65001 >nul
cd /d "%~dp0"
set "DIR=%~dp0"
if "%DIR:~-1%"=="\" set "DIR=%DIR:~0,-1%"
echo == Instalando CutCAM en %DIR% ==

REM 1. Buscar Python (lanzador "py" o "python")
set "PY="
where py >nul 2>nul && set "PY=py -3"
if not defined PY (
    where python >nul 2>nul && set "PY=python"
)
if not defined PY (
    echo.
    echo No se encontro Python. Instala Python 3.8 o superior desde https://www.python.org/downloads/
    echo y marca la casilla "Add python.exe to PATH" durante la instalacion. Luego vuelve a ejecutar este archivo.
    pause
    exit /b 1
)

REM 2. Entorno virtual propio
%PY% -m venv "%DIR%\.venv" || goto :error
"%DIR%\.venv\Scripts\python.exe" -m pip install --upgrade pip || goto :error
"%DIR%\.venv\Scripts\python.exe" -m pip install -r "%DIR%\requirements.txt" || goto :error
"%DIR%\.venv\Scripts\python.exe" "%DIR%\aligerar.py"

REM 3. Lanzador
> "%DIR%\cutcam.bat" echo @echo off
>> "%DIR%\cutcam.bat" echo start "" "%DIR%\.venv\Scripts\pythonw.exe" "%DIR%\cutcam.py" %%*

REM 4. Accesos directos en el escritorio y en el menu Inicio
powershell -NoProfile -ExecutionPolicy Bypass -Command ^
  "$s = New-Object -ComObject WScript.Shell;" ^
  "foreach ($d in @([Environment]::GetFolderPath('Desktop'), [Environment]::GetFolderPath('Programs'))) {" ^
  "  $l = $s.CreateShortcut((Join-Path $d 'CutCAM.lnk'));" ^
  "  $l.TargetPath = '%DIR%\.venv\Scripts\pythonw.exe';" ^
  "  $l.Arguments = '\"%DIR%\cutcam.py\"';" ^
  "  $l.WorkingDirectory = '%DIR%';" ^
  "  $l.Description = 'CAM y control para corte y grabado laser (GRBL)';" ^
  "  $l.Save() }"

echo.
echo Listo. Abre CutCAM desde el acceso directo del escritorio o del menu Inicio.
echo Si el laser no aparece como puerto COM, instala el driver CH340.
pause
exit /b 0

:error
echo.
echo Hubo un error durante la instalacion. Revisa los mensajes de arriba.
pause
exit /b 1
