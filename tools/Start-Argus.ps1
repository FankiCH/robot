param(
    [ValidateSet('patrol', 'lidar', 'depth')]
    [string]$Scene,
    [switch]$BuildOnly,
    [switch]$Verify,
    [switch]$FullPatrol
)

$ErrorActionPreference = 'Stop'
$project = Split-Path -Parent $PSScriptRoot
$webots = $env:WEBOTS_HOME
if (-not $webots) {
    $webots = Join-Path $env:ProgramFiles 'Webots'
}
$bin = Join-Path $webots 'msys64\mingw64\bin'
$app = Join-Path $bin 'webots.exe'
$compiler = Join-Path $bin 'gcc.exe'
if (-not (Test-Path -LiteralPath $app -PathType Leaf)) {
    throw "Webots was not found at '$app'. Set WEBOTS_HOME to your Webots installation."
}

$controller = Join-Path $project 'controllers\warehouse_patrol'
$executable = Join-Path $controller 'warehouse_patrol.exe'
$sources = @(Get-ChildItem -LiteralPath $controller -File | Where-Object { $_.Extension -in '.c', '.h' })
$built = Get-Item -LiteralPath $executable -ErrorAction SilentlyContinue
if (-not $built -or ($sources | Where-Object LastWriteTimeUtc -GT $built.LastWriteTimeUtc)) {
    if (-not (Test-Path -LiteralPath $compiler -PathType Leaf)) {
        throw "The bundled Webots GCC was not found at '$compiler'."
    }
    $env:PATH = "$bin;$(Join-Path $bin 'cpp');$env:PATH"
    $include = Join-Path $webots 'include\controller\c'
    $library = Join-Path $webots 'lib\controller'
    $compileArgs = @('-std=c11', '-Wall', '-Wextra', '-Wpedantic', '-O2', '-I', $include)
    $compileArgs += @($sources | Where-Object Extension -EQ '.c' | ForEach-Object FullName)
    $compileArgs += @('-L', $library, '-lController', '-lm', '-o', $executable)
    & $compiler @compileArgs
    if ($LASTEXITCODE -ne 0) {
        throw "Controller build failed with code $LASTEXITCODE."
    }
}

if ($BuildOnly) {
    Write-Host "Controller ready at $executable"
    exit 0
}

if (-not $Scene) {
    Write-Host 'ARGUS / Webots'
    Write-Host '1. Warehouse patrol'
    Write-Host '2. Lab 01 - lidar'
    Write-Host '3. Lab 02 - depth'
    $selection = Read-Host 'Press Enter for patrol, or choose 2 or 3'
    $Scene = switch ($selection) {
        '2' { 'lidar' }
        '3' { 'depth' }
        default { 'patrol' }
    }
}

$worlds = @{
    patrol = 'warehouse_patrol.wbt'
    lidar = 'lab_01_lidar.wbt'
    depth = 'lab_02_depth.wbt'
}
$world = Join-Path (Join-Path $project 'worlds') $worlds[$Scene]
if ($Verify) {
    $env:ARGUS_VERIFY = if ($FullPatrol) { '2' } else { '1' }
    & $app --batch --fullscreen --mode=fast --stdout --stderr $world
    exit $LASTEXITCODE
}

Remove-Item Env:ARGUS_VERIFY -ErrorAction SilentlyContinue
& $app --batch --fullscreen --mode=realtime $world
exit $LASTEXITCODE
