[CmdletBinding()]
param(
    [Parameter(Mandatory)]
    [ValidateSet('Build', 'Verify')]
    [string]$Action,

    [string]$SourceRoot
)

$ErrorActionPreference = 'Stop'
$lockPath = Join-Path $PSScriptRoot '..\..\config\lidar_camera_calibration_versions.json'
$lock = Get-Content -Raw -LiteralPath $lockPath | ConvertFrom-Json

function Invoke-Docker {
    param([Parameter(ValueFromRemainingArguments)][string[]]$Arguments)
    & docker @Arguments
    if ($LASTEXITCODE -ne 0) {
        throw "docker command failed with exit code $LASTEXITCODE"
    }
}

if ($Action -eq 'Build') {
    if (-not $SourceRoot) {
        throw '-SourceRoot is required for Build'
    }
    $source = (Resolve-Path -LiteralPath $SourceRoot).Path
    $head = (& git -C $source rev-parse HEAD).Trim()
    if ($LASTEXITCODE -ne 0 -or $head -ne $lock.calibration_commit) {
        throw "calibration source commit mismatch: $head"
    }
    $dockerfile = Join-Path $source $lock.dockerfile
    $dockerfileHash = (Get-FileHash -Algorithm SHA256 -LiteralPath $dockerfile).Hash.ToLowerInvariant()
    if ($dockerfileHash -ne $lock.dockerfile_sha256) {
        throw "Dockerfile hash mismatch: $dockerfileHash"
    }
    Invoke-Docker build --platform linux/amd64 -f $dockerfile -t $lock.image $source
}

$inspectText = (& docker image inspect $lock.image 2>&1) | Out-String
if ($LASTEXITCODE -ne 0) {
    throw "image is unavailable: $($lock.image)"
}
$image = ($inspectText | ConvertFrom-Json)[0]
if ($image.Id -ne $lock.image_id -or $image.Architecture -ne $lock.architecture -or $image.Os -ne 'linux') {
    throw "image identity mismatch: id=$($image.Id) arch=$($image.Architecture) os=$($image.Os)"
}

$executables = @(Invoke-Docker run --rm $lock.image ros2 pkg executables direct_visual_lidar_calibration) |
    ForEach-Object { $_.Trim() }
foreach ($name in @('calibrate', 'find_matches_superglue.py', 'initial_guess_auto', 'initial_guess_manual', 'preprocess', 'preprocess_map', 'viewer')) {
    if ($executables -notcontains "direct_visual_lidar_calibration $name") {
        throw "missing calibration executable: $name"
    }
}

Invoke-Docker run --rm $lock.image python3 -c 'import cv2,torch;from models.matching import Matching'
$calibrationHead = ((Invoke-Docker run --rm $lock.image git -C /root/ros2_ws/src/direct_visual_lidar_calibration rev-parse HEAD) | Out-String).Trim()
$superglueHead = ((Invoke-Docker run --rm $lock.image git -C /root/SuperGlue rev-parse HEAD) | Out-String).Trim()
if ($calibrationHead -ne $lock.calibration_commit -or $superglueHead -ne $lock.superglue_commit) {
    throw "container source mismatch: calibration=$calibrationHead superglue=$superglueHead"
}

Write-Output "verified $($lock.image) ($($image.Id))"
