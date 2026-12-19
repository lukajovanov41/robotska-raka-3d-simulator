@echo off
REM Startuvanje na simulatorot na robotskata raka (Windows)
chcp 65001 >nul
cd /d "%~dp0"
where node >nul 2>nul
if errorlevel 1 (
  echo.
  echo Node.js ne e instaliran. Prezemete go LTS od https://nodejs.org i obidete se povtorno.
  pause
  exit /b 1
)
if not exist node_modules (
  echo Instaliranje na zavisnostite ^(prviot pat, okolu 1 minuta^)...
  call npm install
  if errorlevel 1 (
    echo npm install ne uspea.
    pause
    exit /b 1
  )
)
echo Startuvanje na serverot. Prelistuvachot ke se otvori avtomatski.
node server/server.js --open
pause
