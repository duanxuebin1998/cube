[CmdletBinding()]
param(
    [switch]$Setup,
    [switch]$BuildOnly,
    [string]$PythonPath,
    [string]$RunDirectory
)

$ErrorActionPreference = 'Stop'
$simRepository = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../../../..'))
if ([string]::IsNullOrWhiteSpace($RunDirectory)) {
    $RunDirectory = Join-Path $simRepository 'tmp/sensor-safe-simulator'
}
$simRunRoot = [IO.Path]::GetFullPath($RunDirectory)
$simAllowedRoot = [IO.Path]::GetFullPath((Join-Path $simRepository 'tmp')) + [IO.Path]::DirectorySeparatorChar
if (-not $simRunRoot.StartsWith($simAllowedRoot, [StringComparison]::OrdinalIgnoreCase)) {
    throw 'RunDirectory must be a task directory below the repository tmp directory.'
}
[void][IO.Directory]::CreateDirectory($simRunRoot)
$simBuildRoot = Join-Path $simRunRoot 'build'
$simDependencies = Join-Path $simRunRoot 'python-deps'
if ([string]::IsNullOrWhiteSpace($PythonPath)) {
    $simBundledPython = Join-Path $env:USERPROFILE '.cache/codex-runtimes/codex-primary-runtime/dependencies/python/python.exe'
    if (Test-Path -LiteralPath $simBundledPython) {
        $PythonPath = $simBundledPython
    } else {
        $PythonPath = (Get-Command python.exe -ErrorAction Stop).Source
    }
}
$PythonPath = (Resolve-Path -LiteralPath $PythonPath).Path
$simLibrary = Join-Path $simBuildRoot 'sensor_safe_peer.dll'

if ($Setup) {
    if (-not (Test-Path -LiteralPath (Join-Path $simDependencies 'serial/__init__.py'))) {
        & $PythonPath -I -B -m pip install --disable-pip-version-check --no-cache-dir --no-compile --target $simDependencies -r (Join-Path $PSScriptRoot 'requirements.txt')
        if ($LASTEXITCODE -ne 0) { throw "Dependency installation failed: EXIT=$LASTEXITCODE" }
    }
    $simCmake = (Get-Command cmake.exe -ErrorAction Stop).Source
    $simCompiler = (Get-Command gcc.exe -ErrorAction Stop).Source
    $simNinja = (Get-Command ninja.exe -ErrorAction Stop).Source
    & $simCmake -S $PSScriptRoot -B $simBuildRoot -G Ninja "-DCMAKE_C_COMPILER=$simCompiler" "-DCMAKE_MAKE_PROGRAM=$simNinja" -DCMAKE_BUILD_TYPE=Release
    if ($LASTEXITCODE -ne 0) { throw "CMake configuration failed: EXIT=$LASTEXITCODE" }
    & $simCmake --build $simBuildRoot --target sensor_safe_peer
    if ($LASTEXITCODE -ne 0) { throw "Host library build failed: EXIT=$LASTEXITCODE" }
    Write-Output 'HOST_LIBRARY_BUILD_EXIT=0'
}
if ($BuildOnly) { return }
if (-not (Test-Path -LiteralPath $simLibrary)) {
    throw 'Protocol library is missing. Run this script once with -Setup.'
}
Write-Output "Python: $PythonPath"
Write-Output "Runtime: $simRunRoot"
& $PythonPath -I -B (Join-Path $PSScriptRoot 'simulator.py') --library $simLibrary --run-dir $simRunRoot --deps $simDependencies
if ($LASTEXITCODE -ne 0) { throw "Simulator stopped: EXIT=$LASTEXITCODE" }
