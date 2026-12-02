@echo off
REM Sube este repositorio a GitHub. Requiere Git para Windows (https://git-scm.com).
REM Uso: PUBLICAR_EN_GITHUB.cmd https://github.com/USUARIO/robotvision-seguidor-linea.git
if "%~1"=="" (
  echo Falta la URL del repositorio. Ejemplo:
  echo   PUBLICAR_EN_GITHUB.cmd https://github.com/USUARIO/robotvision-seguidor-linea.git
  exit /b 1
)
cd /d "%~dp0"
git remote remove origin 2>nul
git remote add origin %1
git branch -M main
git push -u origin main
echo.
echo Listo. Si Git pidio iniciar sesion, se abrio una ventana de GitHub en el navegador.
pause
