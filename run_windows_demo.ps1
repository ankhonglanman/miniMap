$ErrorActionPreference = "Stop"

$RootDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$DllPath = Join-Path $RootDir "rust\target\release\nav_ffi.dll"
$ManifestPath = Join-Path $RootDir "rust\Cargo.toml"

if (-not (Test-Path $DllPath)) {
    Write-Host "Building nav_ffi.dll in release mode..."
    cargo build --release -p nav-ffi --manifest-path $ManifestPath
}

$Candidates = @(
    "C:\msys64\ucrt64\bin\python.exe",
    "C:\msys64\mingw64\bin\python.exe"
)
$PyExe = $null
foreach ($c in $Candidates) {
    if (Test-Path $c) {
        $PyExe = $c
        break
    }
}
if (-not $PyExe) {
    $Cmd = Get-Command python -ErrorAction SilentlyContinue
    if ($Cmd) { $PyExe = $Cmd.Source }
}
if (-not $PyExe) {
    Write-Error "Python with GTK4 (PyGObject + PyCairo) not found. Install MSYS2 UCRT64 GTK4 packages or use WSL2."
    exit 1
}

$AppPy = Join-Path $RootDir "desktop\linux\app.py"
Write-Host "Launching demo application using $PyExe ..."
& $PyExe $AppPy @args
