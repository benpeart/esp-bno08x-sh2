# Builds and runs the host tests on Windows with MSVC (Visual Studio 2022 or
# its Build Tools, "Desktop development with C++"), from any PowerShell.
# Exits non-zero if a test fails.
#
# Usage:  .\test\host\run_tests.ps1
# On Linux or macOS, use the cmake/ctest commands in test/host/CMakeLists.txt.
$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)

# MSVC only works inside a Developer environment; enter one if needed.
if (-not (Get-Command cl.exe -ErrorAction SilentlyContinue)) {
    $installer = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer'
    $vswhere = Join-Path $installer 'vswhere.exe'
    if (-not (Test-Path $vswhere)) { throw 'Visual Studio Installer not found; install Build Tools for Visual Studio 2022.' }
    $vs = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
    if (-not $vs) { throw 'No Visual Studio install with the "Desktop development with C++" workload found.' }
    $env:PATH = "$installer;$env:PATH" # vsdevcmd looks for vswhere on PATH
    Import-Module (Join-Path $vs 'Common7\Tools\Microsoft.VisualStudio.DevShell.dll')
    Enter-VsDevShell -VsInstallPath $vs -SkipAutomaticLocation -DevCmdArguments '-arch=x64 -host_arch=x64' | Out-Null
}

$build = Join-Path $repo 'build-host'
cmake -S (Join-Path $repo 'test\host') -B $build -G Ninja -DCMAKE_BUILD_TYPE=Debug | Out-Null
if ($LASTEXITCODE) { throw 'CMake configure failed' }
cmake --build $build
if ($LASTEXITCODE) { throw 'Build failed' }
ctest --test-dir $build --output-on-failure
exit $LASTEXITCODE
