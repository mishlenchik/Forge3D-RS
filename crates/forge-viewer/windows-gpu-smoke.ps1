param(
    [string]$OutPath = "target/windows-gpu-smoke.png",
    [string]$Forge3dPath,
    [ValidatePattern("^[0-9a-fA-F]{64}$")]
    [string]$ExpectedBinarySha256,
    [string]$InputGlbPath,
    [ValidatePattern("^[0-9a-fA-F]{64}$")]
    [string]$ExpectedInputSha256
)
$ErrorActionPreference = "Stop"
if ($env:OS -ne "Windows_NT") {
    throw "This smoke test must run on native Windows, not on a cross-build host."
}
$Target = "x86_64-pc-windows-msvc"
$Root = Join-Path $PSScriptRoot "../.."

function Convert-ToFullPath([string]$Path) {
    if ([System.IO.Path]::IsPathRooted($Path)) {
        return [System.IO.Path]::GetFullPath($Path)
    }
    return [System.IO.Path]::GetFullPath((Join-Path (Get-Location).Path $Path))
}

# Use the caller's location for explicitly supplied paths; Cargo runs in the workspace.
$OutPath = Convert-ToFullPath $OutPath
if ([System.IO.Path]::GetExtension($OutPath) -ne ".png") { throw "The output path must end in .png." }
$ReportPath = [System.IO.Path]::ChangeExtension($OutPath, ".json")
if ((Test-Path -LiteralPath $OutPath) -or (Test-Path -LiteralPath $ReportPath)) {
    throw "Use a fresh destination for the smoke frame and its JSON report."
}
if ($Forge3dPath) { $Forge3dPath = Convert-ToFullPath $Forge3dPath }
if ($InputGlbPath) {
    $InputGlbPath = Convert-ToFullPath $InputGlbPath
    if (-not $ExpectedInputSha256 -or -not (Test-Path -LiteralPath $InputGlbPath -PathType Leaf) -or
        [IO.Path]::GetExtension($InputGlbPath) -ine ".glb") {
        throw "Textured proof needs an existing final GLB and its expected SHA-256."
    }
} elseif ($ExpectedInputSha256) { throw "An expected GLB digest needs -InputGlbPath." }
$OutDir = [System.IO.Path]::GetDirectoryName($OutPath)
[System.IO.Directory]::CreateDirectory($OutDir) | Out-Null
$Pending = Join-Path $OutDir (".forge-gpu-smoke-" + [guid]::NewGuid() + ".png")
$StdOut = "$Pending.stdout.log"
$StdErr = "$Pending.stderr.log"

Push-Location $Root
try {
    if (-not $Forge3dPath) {
        $Cargo = (Get-Command cargo -CommandType Application).Source
        $Build = Start-Process -FilePath $Cargo -ArgumentList @(
            "build", "--locked", "--release", "--target", $Target, "-p", "forge-cli", "--bin", "forge3d"
        ) -WindowStyle Hidden -WorkingDirectory (Get-Location).Path -Wait -PassThru `
            -RedirectStandardOutput $StdOut -RedirectStandardError $StdErr
        if ($Build.ExitCode -ne 0) {
            throw "Windows MSVC build failed: $(Get-Content -LiteralPath $StdErr -Raw)"
        }
        $BuildDir = if ($env:CARGO_TARGET_DIR) { $env:CARGO_TARGET_DIR } else { "target" }
        $Forge3dPath = Join-Path (Convert-ToFullPath $BuildDir) "$Target/release/forge3d.exe"
    }
    if (-not (Test-Path -LiteralPath $Forge3dPath -PathType Leaf)) {
        throw "forge3d.exe not found: $Forge3dPath. Pass -Forge3dPath for a custom build directory."
    }
    $BinarySha = (Get-FileHash -LiteralPath $Forge3dPath -Algorithm SHA256).Hash.ToLowerInvariant()
    if ($ExpectedBinarySha256 -and $BinarySha -ine $ExpectedBinarySha256) {
        throw "forge3d executable SHA-256 does not match the expected build."
    }

    $InputSha = $null
    $SmokeArgs = @("gpu-smoke", ('"{0}"' -f $Pending))
    if ($InputGlbPath) {
        $InputSha = (Get-FileHash -LiteralPath $InputGlbPath -Algorithm SHA256).Hash.ToLowerInvariant()
        if ($InputSha -ine $ExpectedInputSha256) { throw "Final GLB SHA-256 does not match the expected asset." }
        $SmokeArgs += @("--input", ('"{0}"' -f $InputGlbPath))
    }

    # This command renders off-screen; no browser, window, or input automation is used.
    $Clock = [System.Diagnostics.Stopwatch]::StartNew()
    $Run = Start-Process -FilePath $Forge3dPath -ArgumentList $SmokeArgs `
        -WindowStyle Hidden -WorkingDirectory (Get-Location).Path -PassThru `
        -RedirectStandardOutput $StdOut -RedirectStandardError $StdErr
    if (-not $Run.WaitForExit(120000)) {
        if (-not $Run.HasExited) { $Run.Kill() }
        $Run.WaitForExit()
        throw "Native wgpu smoke timed out after 120 seconds."
    }
    $Clock.Stop()
    if ($Run.ExitCode -ne 0) {
        throw "Native wgpu smoke failed (exit $($Run.ExitCode)): $(Get-Content -LiteralPath $StdErr -Raw)"
    }
    if ((Get-FileHash -LiteralPath $Forge3dPath -Algorithm SHA256).Hash -ine $BinarySha) {
        throw "forge3d executable changed during its smoke run."
    }
    $Raw = Get-Content -LiteralPath $StdOut -Raw
    $Info = $Raw | ConvertFrom-Json
    $AdapterName = ([string]$Info.adapter.name -replace '\s+', ' ').Trim()
    $SupportedModels = @("RTX 4060", "RTX 4060 Laptop GPU", "GeForce RTX 4060",
        "GeForce RTX 4060 Laptop GPU", "NVIDIA RTX 4060", "NVIDIA RTX 4060 Laptop GPU",
        "NVIDIA GeForce RTX 4060", "NVIDIA GeForce RTX 4060 Laptop GPU")
    if ($Info.status -ne "passed" -or $Info.backend -notin @("vulkan", "dx12") -or
        -not ($Info.headless -is [bool]) -or -not $Info.headless -or
        -not ($Info.software_fallback -is [bool]) -or $Info.software_fallback -or
        $Info.adapter.vendor -ne 0x10de -or
        $Info.adapter.device_type -ne "discretegpu" -or
        $AdapterName -notin $SupportedModels -or
        $Info.adapter.name -match "llvmpipe|softpipe|swiftshader|warp|software|basic render driver") {
        throw "No confirmed NVIDIA RTX 4060 adapter with Vulkan or DX12. Report: $Raw"
    }

    if ($InputGlbPath) {
        if ((Get-FileHash -LiteralPath $InputGlbPath -Algorithm SHA256).Hash -ine $InputSha -or
            $Info.executable_sha256 -ine $BinarySha -or $Info.input_sha256 -ine $InputSha -or
            $Info.asset.sha256 -ine $InputSha -or $Info.asset.mode -ne "embedded_glb" -or
            $Info.mode -ne "wgpu-textured-pbr" -or
            -not ($Info.software_adapter -is [bool]) -or $Info.software_adapter -or
            $Info.asset.texture_width -ne 2048 -or $Info.asset.texture_height -ne 2048 -or
            $Info.asset.pose.clip -ne "idle_and_scan" -or
            [Math]::Abs([double]$Info.asset.pose.time_seconds - 1.65) -gt 0.0001) {
            throw "Native smoke did not confirm the exact, posed 2K textured HELIO GLB and exact executable."
        }
    }

    Add-Type -AssemblyName System.Drawing
    $Image = [System.Drawing.Image]::FromFile($Pending, $true)
    try {
        if ($Image.RawFormat.Guid -ne [System.Drawing.Imaging.ImageFormat]::Png.Guid -or
            $Image.Width -lt 32 -or $Image.Height -lt 32) {
            throw "Smoke output is not a valid rendered PNG (minimum dimensions 32x32)."
        }
        $Bitmap = [System.Drawing.Bitmap]::new($Image)
        try {
            $Colors = [System.Collections.Generic.HashSet[int]]::new()
            for ($y = 0; $y -lt 16; $y++) {
                for ($x = 0; $x -lt 16; $x++) {
                    [void]$Colors.Add($Bitmap.GetPixel(
                        [int]($x * ($Bitmap.Width - 1) / 15),
                        [int]($y * ($Bitmap.Height - 1) / 15)
                    ).ToArgb())
                }
            }
            if ($Colors.Count -lt 8) { throw "Rendered PNG is blank or essentially flat." }
        } finally {
            $Bitmap.Dispose()
        }
        $Width = $Image.Width
        $Height = $Image.Height
    } finally {
        $Image.Dispose()
    }
    if ($Info.frame.width -ne $Width -or $Info.frame.height -ne $Height -or
        $Info.frame.bytes -ne (Get-Item -LiteralPath $Pending).Length) {
        throw "Decoded PNG disagrees with the CLI frame metadata."
    }
    $FrameSha = (Get-FileHash -LiteralPath $Pending -Algorithm SHA256).Hash.ToLowerInvariant()
    if ($InputGlbPath -and $Info.frame.sha256 -ine $FrameSha) {
        throw "CLI and independent PNG digests disagree."
    }
    Move-Item -LiteralPath $Pending -Destination $OutPath
    $PathName = [System.IO.Path]::GetFileName($OutPath)
    $Info.frame.path = $PathName
    $Evidence = [ordered]@{
        path = $PathName
        width = $Width
        height = $Height
        sha256 = $FrameSha
        binary_sha256 = $BinarySha
        native_exit_code = $Run.ExitCode
        observed_utc = [DateTimeOffset]::UtcNow.ToString("o")
        process_ms = [Math]::Round($Clock.Elapsed.TotalMilliseconds, 3)
    }
    if ($InputSha) { $Evidence["input_glb_sha256"] = $InputSha }
    $Info | Add-Member -NotePropertyName "evidence" -NotePropertyValue $Evidence -Force
    $Report = $Info | ConvertTo-Json -Depth 8
    $Report | Set-Content -LiteralPath $ReportPath -Encoding utf8
    $Report | Write-Output
} finally {
    Pop-Location
    foreach ($Scratch in @($Pending, $StdOut, $StdErr)) {
        if (Test-Path -LiteralPath $Scratch -PathType Leaf) { Remove-Item -LiteralPath $Scratch }
    }
}
