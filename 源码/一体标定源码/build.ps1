[CmdletBinding()]
param(
    [Parameter(Position=0)][string]$WorkDir,
    [Parameter(Position=1)][string]$OutputDir
)

& (Join-Path (Split-Path -Parent $PSScriptRoot) 'pack.ps1') -Target 'integrated' @PSBoundParameters
