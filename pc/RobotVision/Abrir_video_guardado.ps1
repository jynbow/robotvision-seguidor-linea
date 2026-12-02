param([string]$Video)
$ErrorActionPreference = 'Stop'
try {
    Add-Type -AssemblyName System.Windows.Forms
    if (-not $Video) {
        $dialog = New-Object System.Windows.Forms.OpenFileDialog
        $dialog.Title = 'Selecciona el video original de la camara'
        $dialog.Filter = 'Videos|*.mp4;*.avi;*.mkv;*.mov;*.mjpeg;*.mjpg|Todos|*.*'
        if ($dialog.ShowDialog() -ne 'OK') { exit 0 }
        $Video = $dialog.FileName
    }
    $Video = (Resolve-Path -LiteralPath $Video).Path
    # Nunca sustituir por RobotVision.exe antiguo: podria ignorar --video.
    $candidates = @(
        'out\build\x64-Release\RobotVisionVideo.exe',
        'out\build\x64-Debug\RobotVisionVideo.exe',
        'cmake-build-debug\RobotVisionVideo.exe',
        'build\Release\RobotVisionVideo.exe',
        'build\Debug\RobotVisionVideo.exe',
        'build\RobotVisionVideo.exe'
    )
    $builds = foreach ($relative in $candidates) {
        $item = Join-Path $PSScriptRoot $relative
        if (Test-Path -LiteralPath $item) { Get-Item -LiteralPath $item }
    }
    $exe = $builds | Sort-Object LastWriteTime -Descending | Select-Object -First 1
    if (-not $exe) { throw 'Primero compila el destino RobotVisionVideo en Visual Studio/CMake.' }
    $env:PATH = 'C:\opencv\build\x64\vc16\bin;' + $env:PATH
    Write-Host 'Prueba local SIN motores. Abre http://localhost:8082 en el navegador.'
    Write-Host 'El primer cuadro queda pausado. Cierra esta ventana para terminar.'
    & $exe.FullName --video $Video --port 8082
    if ($LASTEXITCODE -ne 0) { throw "El programa termino con codigo $LASTEXITCODE." }
} catch {
    Write-Host $_ -ForegroundColor Red
    [void](Read-Host 'Pulsa Enter para cerrar')
    exit 1
}
