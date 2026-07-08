<#
.SYNOPSIS
  Configure, build, and run the host unit tests for the weather-balloon firmware,
  then produce a gcov-based coverage report and enforce the 80% line-coverage gate.

.DESCRIPTION
  Runs entirely on the host (no ESP32 hardware). The firmware modules under src/
  are compiled against the Arduino/sensor fakes in test/fakes/, exercised with
  GoogleTest, and measured with gcovr (a gcov front-end). An HTML report is
  written to test/build/coverage/index.html.

  Requires g++, cmake, ninja (or another CMake generator) and gcovr on PATH.
  On this Windows machine these are provided by scoop (gcc, cmake, ninja) and
  uv-installed gcovr; the script prepends the common scoop/uv locations to PATH
  if it finds them.

.PARAMETER MinCoverage
  Minimum acceptable line-coverage percentage. Defaults to 80.

.PARAMETER Clean
  Delete the build directory before configuring.
#>
[CmdletBinding()]
param(
  [double]$MinCoverage = 80,
  [switch]$Clean
)

$ErrorActionPreference = 'Stop'

$repoRoot = Split-Path -Parent $PSScriptRoot
$testDir = Join-Path $repoRoot 'test'
$buildDir = Join-Path $testDir 'build'
$covDir = Join-Path $buildDir 'coverage'

# Best-effort: make scoop/uv-installed toolchains discoverable.
$extraPaths = @(
  (Join-Path $env:USERPROFILE 'scoop\shims'),
  (Join-Path $env:USERPROFILE 'scoop\apps\gcc\current\bin'),
  (Join-Path $env:USERPROFILE '.local\bin')
)
foreach ($p in $extraPaths) {
  if ((Test-Path $p) -and ($env:PATH -notlike "*$p*")) {
    $env:PATH = "$p;$env:PATH"
  }
}

function Require-Tool([string]$name) {
  if (-not (Get-Command $name -ErrorAction SilentlyContinue)) {
    throw "Required tool '$name' not found on PATH. Install it (e.g. scoop install $name) and retry."
  }
}

Require-Tool g++
Require-Tool cmake
Require-Tool gcovr

if ($Clean -and (Test-Path $buildDir)) {
  Remove-Item -Recurse -Force $buildDir
}

$generator = if (Get-Command ninja -ErrorAction SilentlyContinue) { 'Ninja' } else { 'Unix Makefiles' }

Write-Host "==> Configuring ($generator)" -ForegroundColor Cyan
cmake -S $testDir -B $buildDir -G $generator -DCMAKE_BUILD_TYPE=Debug `
  -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++
if ($LASTEXITCODE -ne 0) { throw "CMake configure failed." }

Write-Host "==> Building" -ForegroundColor Cyan
cmake --build $buildDir
if ($LASTEXITCODE -ne 0) { throw "Build failed." }

Write-Host "==> Running tests" -ForegroundColor Cyan
& (Join-Path $buildDir 'wb_tests.exe')
if ($LASTEXITCODE -ne 0) { throw "Tests failed." }

Write-Host "==> Measuring coverage (gate: $MinCoverage% lines)" -ForegroundColor Cyan
New-Item -ItemType Directory -Force -Path $covDir | Out-Null
gcovr --root $repoRoot --filter 'src/' `
  --exclude-throw-branches `
  --print-summary `
  --html-details (Join-Path $covDir 'index.html') `
  --fail-under-line $MinCoverage
$gate = $LASTEXITCODE

Write-Host ""
Write-Host "HTML report: $(Join-Path $covDir 'index.html')" -ForegroundColor Green
if ($gate -ne 0) {
  Write-Host "Coverage gate FAILED (line coverage below $MinCoverage%)." -ForegroundColor Red
  exit $gate
}
Write-Host "Coverage gate PASSED." -ForegroundColor Green
