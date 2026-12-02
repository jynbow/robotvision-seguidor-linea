@echo off
rem ==========================================================================
rem  COMPILAR_ROBOTVISION.cmd
rem  Compila RobotVision.exe (Release, x64) y lo copia a ..\1_ejecutar.
rem
rem  Requisitos:
rem   - Visual Studio Build Tools (2022 o 2026) con "Desarrollo para el
rem     escritorio con C++" y "Herramientas de CMake de C++ para Windows".
rem   - OpenCV 4.11.0 oficial descomprimido en C:\opencv
rem     (debe existir C:\opencv\build\OpenCVConfig.cmake).
rem
rem  Uso: doble clic sobre este archivo.
rem ==========================================================================
setlocal
cd /d "%~dp0"

rem ---- 0. Descomprimir las cabeceras de asio (solo la primera vez) ---------
if not exist "%~dp0include\asio.hpp" (
    echo Descomprimiendo cabeceras de asio...
    tar -xf "%~dp0asio_headers.zip" -C "%~dp0include"
    if errorlevel 1 (
        echo [ERROR] No se pudo descomprimir asio_headers.zip
        goto :fin_error
    )
)

rem ---- 1. Buscar Visual Studio / Build Tools con vswhere -------------------
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
if not exist "%VSWHERE%" (
    echo [ERROR] No se encontro vswhere.exe. Instala Visual Studio Build Tools.
    goto :fin_error
)
set "VSPATH="
for /f "usebackq tokens=*" %%i in (`"%VSWHERE%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VSPATH=%%i"
if not defined VSPATH (
    echo [ERROR] Visual Studio no tiene el compilador de C++ x64 instalado.
    echo         Abre el Visual Studio Installer y agrega "Desarrollo para el escritorio con C++".
    goto :fin_error
)
echo Usando Visual Studio en: %VSPATH%

rem ---- 2. Cargar el entorno del compilador de 64 bits -----------------------
call "%VSPATH%\VC\Auxiliary\Build\vcvars64.bat" >nul
if errorlevel 1 (
    echo [ERROR] No se pudo cargar vcvars64.bat
    goto :fin_error
)

rem ---- 3. Verificar CMake y OpenCV ------------------------------------------
where cmake >nul 2>nul
if errorlevel 1 (
    echo [ERROR] No se encontro cmake. En el Visual Studio Installer agrega
    echo         "Herramientas de CMake de C++ para Windows".
    goto :fin_error
)
rem Buscar el OpenCV precompilado para Windows en las rutas mas comunes
set "OCV="
for %%d in ("C:\opencv\build" "C:\opencv-4.11.0\opencv\build" "C:\opencv-4.11.0\build" "D:\opencv\build") do (
    if not defined OCV if exist "%%~d\OpenCVConfig.cmake" set "OCV=%%~d"
)
if not defined OCV (
    echo [ERROR] No se encontro OpenCV PRECOMPILADO ^(falta la carpeta build^).
    echo         Descarga en https://opencv.org/releases/ el boton "Windows"
    echo         ^(opencv-4.11.0-windows.exe, NO "Sources"^), ejecutalo y
    echo         extraelo en C:\  para que quede C:\opencv\build
    goto :fin_error
)
echo OpenCV encontrado en: %OCV%

rem El paquete de OpenCV 4.11 trae binarios para vc15/vc16/vc17. El compilador
rem de VS 2026 (MSVC 19.5x) es mas nuevo que lo que reconoce OpenCVConfig.cmake,
rem asi que se apunta CMake directo a x64\vcXX\lib (MSVC es compatible hacia atras).
set "OCV_RT="
for %%v in (vc17 vc16 vc15) do (
    if not defined OCV_RT if exist "%OCV%\x64\%%v\lib\OpenCVConfig.cmake" set "OCV_RT=%%v"
)
if not defined OCV_RT (
    echo [ERROR] No se encontro %OCV%\x64\vc16\lib ni vc17\lib
    goto :fin_error
)
echo Binarios de OpenCV: x64\%OCV_RT%

rem ---- 4. Elegir generador: Ninja si esta, si no NMake (viene con MSVC) -----
set "GEN=NMake Makefiles"
where ninja >nul 2>nul && set "GEN=Ninja"
echo Generador: %GEN%

rem Carpeta de compilacion limpia (evita cache de otro generador)
set "BUILD=%~dp0out\build\cmd-release"
if exist "%BUILD%" rmdir /s /q "%BUILD%"

cmake -S "%~dp0." -B "%BUILD%" -G "%GEN%" -DCMAKE_BUILD_TYPE=Release -DOpenCV_DIR="%OCV%\x64\%OCV_RT%\lib"
if errorlevel 1 goto :fin_error

cmake --build "%BUILD%" --target RobotVision
if errorlevel 1 goto :fin_error

rem ---- 5. Copiar el ejecutable nuevo a 1_ejecutar (guardando el anterior) ---
set "DEST=%~dp0..\1_ejecutar"
if exist "%DEST%\RobotVision.exe" if not exist "%DEST%\RobotVision_anterior.exe" (
    copy /y "%DEST%\RobotVision.exe" "%DEST%\RobotVision_anterior.exe" >nul
)
copy /y "%BUILD%\RobotVision.exe" "%DEST%\RobotVision.exe" >nul
if errorlevel 1 (
    echo [ERROR] No se pudo copiar el exe. Cierra RobotVision si esta abierto.
    goto :fin_error
)

echo.
echo ==============================================================
echo  LISTO: 1_ejecutar\RobotVision.exe actualizado.
echo  El ejecutable anterior quedo como RobotVision_anterior.exe
echo  Ahora abre 1_ejecutar\INICIAR_ROBOTVISION.cmd
echo ==============================================================
pause
exit /b 0

:fin_error
echo.
echo La compilacion NO termino. Revisa el mensaje de arriba.
pause
exit /b 1
