@echo off
rem Instalacja Robot-FTDI na Windowsie:
rem   1) budowanie programu (make),
rem   2) skrot "Robot FTDI" na pulpicie z ikona glowy.
rem Uruchomienie: dwuklik na tym pliku.

setlocal
cd /d "%~dp0..\.."

echo == Budowanie ==
make
if errorlevel 1 (
    echo Budowanie nie powiodlo sie.
    pause
    exit /b 1
)

echo == Skrot na pulpicie ==
powershell -NoProfile -ExecutionPolicy Bypass -Command ^
  "$desktop = [Environment]::GetFolderPath('Desktop');" ^
  "$s = (New-Object -ComObject WScript.Shell).CreateShortcut((Join-Path $desktop 'Robot FTDI.lnk'));" ^
  "$s.TargetPath = '%CD%\robot_ftdi.exe';" ^
  "$s.WorkingDirectory = '%CD%';" ^
  "$s.IconLocation = '%CD%\assets\images\glowa.ico';" ^
  "$s.Description = 'Sterowanie glowa robota';" ^
  "$s.Save()"
if errorlevel 1 (
    echo Nie udalo sie utworzyc skrotu.
    pause
    exit /b 1
)

echo Gotowe. Uruchom skrot "Robot FTDI" z pulpitu.
pause
