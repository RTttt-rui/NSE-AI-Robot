[CmdletBinding()]
param(
    [ValidateSet('all', 'lower', 'upper', 'chassis', 'gimbal')]
    [string]$Project = 'all',
    [ValidateRange(1, 64)]
    [int]$Jobs = 8
)

$ErrorActionPreference = 'Stop'
$repositoryRoot = Split-Path -Parent $PSScriptRoot
# 目录重命名前的旧别名保留兼容：chassis -> lower，gimbal -> upper。
if ($Project -eq 'chassis') { $Project = 'lower' }
if ($Project -eq 'gimbal') { $Project = 'upper' }
$projects = [ordered]@{
    lower = 'lower_board'
    upper = 'upper_board'
}

foreach ($tool in @('cmake', 'ninja', 'arm-none-eabi-gcc', 'arm-none-eabi-objcopy', 'arm-none-eabi-size')) {
    if (-not (Get-Command $tool -ErrorAction SilentlyContinue)) {
        throw "Required tool is missing from PATH: $tool"
    }
}

foreach ($entry in $projects.GetEnumerator()) {
    if ($Project -ne 'all' -and $Project -ne $entry.Key) { continue }
    $sourceDirectory = Join-Path $repositoryRoot $entry.Value
    Write-Host "Building $($entry.Key): $sourceDirectory"
    Push-Location -LiteralPath $sourceDirectory
    try {
        & cmake -S . -B build/unified -G Ninja
        if ($LASTEXITCODE -ne 0) { throw "CMake configuration failed for $($entry.Key)" }
        & cmake --build build/unified --parallel $Jobs
        if ($LASTEXITCODE -ne 0) { throw "Firmware build failed for $($entry.Key)" }
    }
    finally {
        Pop-Location
    }
}
