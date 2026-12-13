# ==============================================================================
# minorCV Full Build & Renode Regression Verification Script (Windows PowerShell)
# ==============================================================================
param(
    [string]$ArmToolchainDir = "$env:LOCALAPPDATA\Programs\Arm-GNU-15.2\bin",
    [string]$RenodeExe       = "$env:LOCALAPPDATA\Programs\Renode-1.17.1\renode_1.17.1-portable\renode.exe"
)

$ErrorActionPreference = "Stop"
$RepoRoot = Split-Path -Parent $PSScriptRoot
Push-Location $RepoRoot

function Invoke-Build {
    param([string]$BuildDir, [string]$Backend, [string]$SelfTests)
    Write-Host "`n>>> Building $BuildDir (BACKEND=$Backend, ENABLE_SELF_TESTS=$SelfTests)..." -ForegroundColor Cyan
    $cmakeArgs = @(
        "-G", "Ninja",
        "-B", $BuildDir,
        "-DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake",
        "-DTARGET_BACKEND=$Backend",
        "-DENABLE_SELF_TESTS=$SelfTests",
        "-DCMAKE_BUILD_TYPE=Debug"
    )
    if (Test-Path $ArmToolchainDir) {
        $cmakeArgs += "-DARM_TOOLCHAIN_DIR=$ArmToolchainDir"
    }
    & cmake @cmakeArgs
    if ($LASTEXITCODE -ne 0) { throw "CMake configure failed for $BuildDir" }
    & cmake --build $BuildDir
    if ($LASTEXITCODE -ne 0) { throw "CMake build failed for $BuildDir" }
}

try {
    # 1. Build all three configurations
    Invoke-Build -BuildDir "build-renode"     -Backend "RENODE"     -SelfTests "ON"
    Invoke-Build -BuildDir "build-renode-app" -Backend "RENODE"     -SelfTests "OFF"
    Invoke-Build -BuildDir "build-hw"         -Backend "STM32H7_HW" -SelfTests "ON"

    # 2. Verify host Python protocol parser, frame grabber, web inspector & Studio engine
    Write-Host "`n>>> Running host Python self-tests..." -ForegroundColor Cyan
    & python tools/proto_parser.py --self-test
    if ($LASTEXITCODE -ne 0) { throw "proto_parser.py self-test failed" }
    & python tools/minorcv_studio.py --self-test
    if ($LASTEXITCODE -ne 0) { throw "minorcv_studio.py self-test failed" }
    & python tools/grab_frame.py --self-test
    if ($LASTEXITCODE -ne 0) { throw "grab_frame.py self-test failed" }
    & python tools/live_web.py --self-test
    if ($LASTEXITCODE -ne 0) { throw "live_web.py self-test failed" }

    # 3. Run Renode headless and assert all Step 0..8 PASS markers
    Write-Host "`n>>> Running Renode headless regression..." -ForegroundColor Cyan
    if (-not (Test-Path $RenodeExe)) {
        throw "Renode executable not found at: $RenodeExe"
    }

    $output = & $RenodeExe --disable-xwt --port -1 -e "include @sim/run.resc; sleep 18; quit" 2>&1 | Out-String
    Write-Host $output

    $requiredMarkers = @(
        "[PASS] Step0 STM32H7 Boot OK",
        "[PASS] Step1 Memory & FB OK",
        "[PASS] Step2 Virtual CSI Pipeline OK",
        "[PASS] Step3 imlib & Protocol OK",
        "[PASS] Step4 MicroPython Binding OK",
        "[PASS] Step5 Extended imlib & PyProto OK",
        "[PASS] Step6 Fused Pipeline & OpenMV Features OK",
        "[PASS] Step7 Dual-Mode CIE Lab & Zero-FB Streaming OK",
        "[PASS] Step8 C Bugfix & Stress Tests OK",
        "[PASS] Step8 Py Stale-Image & Stream Guards OK"
    )

    foreach ($marker in $requiredMarkers) {
        if ($output -notmatch [regex]::Escape($marker)) {
            throw "Missing required PASS marker in Renode output: $marker"
        }
    }

    Write-Host "`n============================================================" -ForegroundColor Green
    Write-Host "[ALL PASS] Builds (RENODE/APP/HW) + Host Tools + Renode Step0-8 OK" -ForegroundColor Green
    Write-Host "============================================================" -ForegroundColor Green
} finally {
    Pop-Location
}
