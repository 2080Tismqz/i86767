# SPDX-License-Identifier: AGPL-3.0-only
param([string]$Bin='C:/AMDDesignTools/2026.1/Vivado/bin')
$ErrorActionPreference='Stop'
New-Item -ItemType Directory -Force "$PSScriptRoot/work" | Out-Null
Push-Location "$PSScriptRoot/work"
try {
    $files=(Get-ChildItem ../rtl/*.v,../sim/*.v).FullName
    & "$Bin/xvlog.bat" -i ../rtl @files
    if($LASTEXITCODE){throw 'compile failed'}
    foreach($top in 'tb_i86767','spi20','spi24','spi32'){
        & "$Bin/xelab.bat" $top -O0 -s $top
        if($LASTEXITCODE){throw 'elaboration failed'}
        & "$Bin/xsim.bat" $top -runall -log "$top.log"
        if($LASTEXITCODE -or !(Select-String -Quiet -Path "$top.log" -Pattern '=== ALL .* TESTS PASSED ===')){throw "$top failed"}
    }
} finally {Pop-Location}
