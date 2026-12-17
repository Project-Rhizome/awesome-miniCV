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
    param(
        [string]$BuildDir,
        [string]$Backend,
        [string]$SelfTests,
        [string]$BuildType = "Debug"
    )
    Write-Host "`n>>> Building $BuildDir (BACKEND=$Backend, ENABLE_SELF_TESTS=$SelfTests, TYPE=$BuildType)..." -ForegroundColor Cyan
    $cmakeArgs = @(
        "-G", "Ninja",
        "-B", $BuildDir,
        "-DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake",
        "-DTARGET_BACKEND=$Backend",
        "-DENABLE_SELF_TESTS=$SelfTests",
        "-DCMAKE_BUILD_TYPE=$BuildType"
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
    # 1. Build all four configurations (including production STM32H7_HW Release LTO)
    Invoke-Build -BuildDir "build-renode"     -Backend "RENODE"     -SelfTests "ON"  -BuildType "Debug"
    Invoke-Build -BuildDir "build-renode-app" -Backend "RENODE"     -SelfTests "OFF" -BuildType "Debug"
    Invoke-Build -BuildDir "build-hw"         -Backend "STM32H7_HW" -SelfTests "ON"  -BuildType "Debug"
    Invoke-Build -BuildDir "build-hw-release" -Backend "STM32H7_HW" -SelfTests "OFF" -BuildType "Release"

    # 1b. Syntax-check single-header C99 host decoder strictly under -std=c99 -Wall -Wextra -Werror
    $armGcc = Join-Path $ArmToolchainDir "arm-none-eabi-gcc.exe"
    if (-not (Test-Path $armGcc)) {
        $cmdObj = Get-Command arm-none-eabi-gcc -ErrorAction SilentlyContinue
        if ($cmdObj) { $armGcc = $cmdObj.Source }
    }
    if (-not (Test-Path $armGcc)) {
        throw "arm-none-eabi-gcc not found for strict C99 minorcv_rx.h check"
    }
    Write-Host "`n>>> Checking examples/host_c_decoder/minorcv_rx.h (C99 strict)..." -ForegroundColor Cyan
    & $armGcc -std=c99 -Wall -Wextra -Werror -x c -fsyntax-only examples/host_c_decoder/minorcv_rx.h
    if ($LASTEXITCODE -ne 0) { throw "minorcv_rx.h C99 check failed" }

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

    # 3. Run Renode headless and assert all Step 0..9 PASS markers
    Write-Host "`n>>> Running Renode headless regression..." -ForegroundColor Cyan
    if (-not (Test-Path $RenodeExe)) {
        throw "Renode executable not found at: $RenodeExe"
    }

    # Temporarily relax ErrorActionPreference around native stderr capture (PS 5.1 converts 2>&1 to ErrorRecord)
    $prevEap = $ErrorActionPreference
    $ErrorActionPreference = "Continue"
    $output = & $RenodeExe --disable-xwt --port -1 -e "include @sim/run.resc; sleep 18; quit" 2>&1 | Out-String
    $renodeExit = $LASTEXITCODE
    $ErrorActionPreference = $prevEap
    Write-Host $output
    if ($renodeExit -ne 0) {
        throw "Renode exited with non-zero code: $renodeExit"
    }

    $forbiddenMarkers = @(
        "[FAIL]",
        "Traceback (most recent call last)",
        "HardFault",
        "BusFault",
        "UsageFault",
        "MemManage"
    )
    foreach ($bad in $forbiddenMarkers) {
        if ($output -match [regex]::Escape($bad)) {
            throw "Detected failure/fault marker in Renode output: $bad"
        }
    }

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
        "[PASS] Step8 Py Stale-Image & Stream Guards OK",
        "[PASS] Step9 Stage1 MVP (Storage/Time/Math/Machine) OK"
    )

    foreach ($marker in $requiredMarkers) {
        if ($output -notmatch [regex]::Escape($marker)) {
            throw "Missing required PASS marker in Renode output: $marker"
        }
    }

    Write-Host "`n============================================================" -ForegroundColor Green
    Write-Host "[ALL PASS] Builds (RENODE/APP/HW) + Host Tools + Renode Step0-9 OK" -ForegroundColor Green
    Write-Host "============================================================" -ForegroundColor Green
} finally {
    Pop-Location
}
