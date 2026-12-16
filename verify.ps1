# Run from PowerShell with Python, ziglang, numpy and scipy on PATH.
param([switch]$Live)
$ErrorActionPreference = 'Stop'
Push-Location $PSScriptRoot
try {
    $flags = '-std=c++20','-O3','-mavx2','-mfma','-DNDEBUG','-Wall','-Wextra','-Wno-unused-parameter','-Isrc'
    .\build.ps1
    if ($LASTEXITCODE) { throw "Windows build failed" }
    $cases = 'validate_physics','invariants','operating_points','stress','auto_drive','capture_audio','throughput','gearbox_test','starter_test'
    foreach ($case in $cases) {
        python -m ziglang c++ @flags "tests\$case.cpp" -o "$case.exe"
        if ($LASTEXITCODE) { throw "$case build failed" }
    }
    foreach ($case in $cases) {
        & ".\$case.exe"
        if ($LASTEXITCODE) { throw "$case failed" }
        if ($case -eq 'capture_audio') {
            python tests\verify_audio.py
            if ($LASTEXITCODE) { throw "Acoustic checks failed" }
        }
    }
    if ($Live) {
        .\GT3PhysicsSim.exe --verify-capture tests\tmp_live
        if ($LASTEXITCODE) { throw "Live HUD, device or frame-rate check failed" }
        python tests\verify_live.py
        if ($LASTEXITCODE) { throw "Live WAV check failed" }
    }
} finally {
    Pop-Location
}
