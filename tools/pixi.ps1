# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Run the Pixi release pinned in source/cli/core/pixi-bootstrap.json on this repository.
# Usage: tools\pixi.bat <pixi subcommand> [arguments...] | tools\pixi.bat --path
# Call it through tools\pixi.bat: this script reads the process command line, not PowerShell arguments.

$ErrorActionPreference = "Stop"
# Read the raw arguments: PowerShell would consume a "--" that Pixi needs before the command it runs.
$commandLine = [Environment]::GetCommandLineArgs()
$scriptIndex = 0
while ($scriptIndex -lt $commandLine.Count -and -not $commandLine[$scriptIndex].EndsWith("pixi.ps1", "OrdinalIgnoreCase")) {
    $scriptIndex++
}
$arguments = @($commandLine | Select-Object -Skip ($scriptIndex + 1))
$ProgressPreference = "SilentlyContinue"

$root = Split-Path -Parent $PSScriptRoot
$metadata = Get-Content -Raw (Join-Path $root "source/cli/core/pixi-bootstrap.json") | ConvertFrom-Json
$release = $metadata.platforms."windows-x86_64"
$directory = Join-Path $root "_build/cache/pixi/$($metadata.version)/windows-x86_64"
$pixi = Join-Path $directory "pixi.exe"
# The CPU build pool has a stale NVIDIA driver whose nvcuda64.dll crashes during Rattler's host probes.
# Windows loads a DLL from the executable's directory first, so this invalid file blocks the system driver.
$blocker = Join-Path $directory "nvcuda.dll"
$blockerBytes = [Text.Encoding]::ASCII.GetBytes(
    "Intentionally invalid DLL: prevent CPU-only Pixi builds from loading the system CUDA driver.`n"
)

function Test-Pixi([string] $Path) {
    (Test-Path -LiteralPath $Path -PathType Leaf) -and ((Get-FileHash -LiteralPath $Path -Algorithm SHA256).Hash -eq $release.sha256)
}

if (-not (Test-Pixi $pixi) -or -not (Test-Path -LiteralPath $blocker)) {
    New-Item -ItemType Directory -Force -Path $directory | Out-Null
    $mutex = New-Object System.Threading.Mutex($false, "Global\isaacsim-pixi-$($metadata.version)")
    try {
        try { [void] $mutex.WaitOne() } catch [System.Threading.AbandonedMutexException] { }
        if (-not (Test-Pixi $pixi)) {
            $download = "$pixi.$PID.download"
            Write-Host "Downloading Pixi $($metadata.version) from $($release.url)"
            $proxy = @{}
            if ($env:HTTPS_PROXY) { $proxy = @{ Proxy = $env:HTTPS_PROXY } }
            [Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
            for ($attempt = 1; ; $attempt++) {
                try {
                    Invoke-WebRequest -UseBasicParsing -Uri $release.url -OutFile $download @proxy
                    break
                } catch {
                    if ($attempt -ge 3) { throw }
                    Start-Sleep -Seconds (5 * $attempt)
                }
            }
            if (-not (Test-Pixi $download)) {
                Remove-Item -LiteralPath $download -Force
                throw "The Pixi download from $($release.url) does not match its pinned SHA-256"
            }
            Move-Item -LiteralPath $download -Destination $pixi -Force
        }
        if (-not (Test-Path -LiteralPath $blocker)) {
            [IO.File]::WriteAllBytes($blocker, $blockerBytes)
        }
    } finally {
        $mutex.ReleaseMutex()
        $mutex.Dispose()
    }
}

if ($arguments.Count -eq 1 -and $arguments[0] -eq "--path") {
    Write-Output $pixi
    exit 0
}
if ($arguments.Count -eq 0) {
    [Console]::Error.WriteLine("Usage: tools/pixi.bat <pixi subcommand> [arguments...] | tools/pixi.bat --path")
    exit 2
}

# Caller build and Python variables must not leak into locked environments.
foreach ($name in "CC", "CXX", "CUDAHOSTCXX", "CMAKE_PREFIX_PATH", "CPATH", "CPLUS_INCLUDE_PATH", "INCLUDE",
    "LD_LIBRARY_PATH", "LIB", "LIBPATH", "LIBRARY_PATH", "PKG_CONFIG_PATH", "PYTHONHOME", "PYTHONPATH") {
    Remove-Item -LiteralPath "Env:$name" -ErrorAction SilentlyContinue
}
$env:PIXI_NO_CONFIG = "1"
$env:PIXI_TLS_ROOT_CERTS = "webpki"
$env:PYTHONDONTWRITEBYTECODE = "1"
# Explicit values are required: empty overrides are not preserved reliably by every Windows process launcher.
$env:CONDA_OVERRIDE_CUDA = "0"
$env:CONDA_OVERRIDE_CUDA_ARCH = "0.0"
# A quote can enclose several semicolon-separated directories on CI runners and breaks MSVC batch activation.
$env:PATH = $env:PATH.Replace('"', "")

$rest = @($arguments | Select-Object -Skip 1)
& $pixi $arguments[0] --manifest-path (Join-Path $root "pixi.toml") @rest
exit $LASTEXITCODE
