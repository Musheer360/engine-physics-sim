# Build script for Porsche 911 GT3 (992) MA2.75 1:1 Physics & Acoustic Simulator
# Native x86_64 Windows C++20 with AVX2 + FMA3 + Direct3D 11 + WASAPI
$ErrorActionPreference = "Stop"

Write-Host "Building GT3PhysicsSim.exe (C++20, AVX2+FMA3, Direct3D 11, WASAPI)..." -ForegroundColor Cyan

python -m ziglang c++ `
    -std=c++20 -O3 -mavx2 -mfma -DNDEBUG -Wall -Wextra -Wno-unused-parameter `
    -Isrc src\main.cpp `
    -o GT3PhysicsSim.exe `
    -ld3d11 -ldxgi -ld3dcompiler_47 -lole32 -lavrt -luuid -lgdi32 -luser32

if ($LASTEXITCODE -ne 0) {
    Write-Error "Build failed!"
    exit 1
}

Write-Host "Build succeeded: GT3PhysicsSim.exe" -ForegroundColor Green
