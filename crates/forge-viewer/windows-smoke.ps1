param([switch]$CompileOnly)
$ErrorActionPreference = "Stop"
$Target = "x86_64-pc-windows-msvc"
$Root = Join-Path $PSScriptRoot "../.."
$Smoke = "egui_paints_viewport_and_reload_updates_scene"

Push-Location $Root
try {
    cargo build --locked --release --target $Target -p forge-cli --features viewer
    if ($LASTEXITCODE -ne 0) { throw "MSVC CLI/native viewer build failed." }

    if ($CompileOnly) {
        cargo test --locked --release --target $Target -p forge-viewer --no-run $Smoke
        if ($LASTEXITCODE -ne 0) { throw "MSVC headless smoke test build failed." }
        Write-Output "MSVC native viewer and headless smoke test compiled; smoke executable not run."
    } else {
        $Output = cargo test --locked --release --target $Target -p forge-viewer $Smoke -- --nocapture
        if ($LASTEXITCODE -ne 0) { throw "MSVC headless smoke test failed." }
        $Output | Write-Output
        if (-not ($Output -match "egui_paints_viewport_and_reload_updates_scene \.\.\. ok")) {
            throw "Headless viewer smoke did not report a passing test."
        }
    }
} finally {
    Pop-Location
}
