# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

# Emit only the launch alias on stdout; the batch launcher consumes it directly.
$ErrorActionPreference = 'Stop'
try {
    $installRoot = [IO.Path]::GetFullPath($env:ISAACSIM_INSTALL_ROOT).TrimEnd('\')
    $aliasParent = Join-Path ([IO.Path]::GetTempPath()) 'isim'
    $hasher = [Security.Cryptography.SHA256]::Create()
    try {
        $digest = $hasher.ComputeHash([Text.Encoding]::UTF8.GetBytes($installRoot.ToUpperInvariant()))
    } finally {
        $hasher.Dispose()
    }
    $aliasName = ([BitConverter]::ToString($digest) -replace '-', '').Substring(0, 16)
    $aliasPath = Join-Path $aliasParent $aliasName
    if ($aliasPath.Length -ge $installRoot.Length) {
        throw 'The temporary directory cannot provide a shorter installation path.'
    }
    # A stable alias preserves Kit caches and can be shared by concurrent launches.
    New-Item -ItemType Directory -Path $aliasParent -Force | Out-Null
    if (-not (Test-Path -LiteralPath $aliasPath)) {
        try {
            New-Item -ItemType Junction -Path $aliasPath -Target $installRoot | Out-Null
        } catch {
            # Another launcher may have created the same alias concurrently.
            if (-not (Test-Path -LiteralPath $aliasPath)) { throw }
        }
    }
    $aliasItem = Get-Item -LiteralPath $aliasPath -Force
    if ($aliasItem.LinkType -ne 'Junction' -or
        -not [string]::Equals([string]$aliasItem.Target, $installRoot, [StringComparison]::OrdinalIgnoreCase)) {
        throw 'The launch alias already exists and does not point to this installation.'
    }
    Write-Output $aliasPath
} catch {
    [Console]::Error.WriteLine("Isaac Sim could not shorten the DLL search paths: $($_.Exception.Message) Use a short installation directory or junction.")
    exit 1
}
