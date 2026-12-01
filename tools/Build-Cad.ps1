param(
    [string] $SolidWorksHome = '',
    [string] $TemplateDirectory = '',
    [switch] $VerifyOnly
)

$ErrorActionPreference = 'Stop'
if ($PSVersionTable.PSEdition -ne 'Desktop') {
    $classicPowerShell = Join-Path $env:WINDIR 'System32\WindowsPowerShell\v1.0\powershell.exe'
    $cadArguments = @('-NoProfile', '-STA', '-File', $PSCommandPath)
    if ($SolidWorksHome) { $cadArguments += @('-SolidWorksHome', $SolidWorksHome) }
    if ($TemplateDirectory) { $cadArguments += @('-TemplateDirectory', $TemplateDirectory) }
    if ($VerifyOnly) { $cadArguments += '-VerifyOnly' }
    & $classicPowerShell @cadArguments
    exit $LASTEXITCODE
}

. (Join-Path $PSScriptRoot 'Resolve-SolidWorks.ps1')
$swPaths = Resolve-SolidWorksPaths -SolidWorksHome $SolidWorksHome -TemplateDirectory $TemplateDirectory
$interopDirectory = $swPaths.InteropDirectory
$TemplateDirectory = $swPaths.TemplateDirectory
$references = @(
    (Join-Path $interopDirectory 'SolidWorks.Interop.sldworks.dll'),
    (Join-Path $interopDirectory 'SolidWorks.Interop.swconst.dll')
)
foreach ($reference in $references) {
    Add-Type -Path $reference
}
Add-Type -AssemblyName System.Web.Extensions
$references += [System.Web.Script.Serialization.JavaScriptSerializer].Assembly.Location
Add-Type -Path (Join-Path $PSScriptRoot 'BuildArm.cs') -ReferencedAssemblies $references
$projectRoot = (Get-Item -LiteralPath $PSScriptRoot).Parent.FullName
try {
    if (-not $VerifyOnly) { [ArmCadBuilder]::Build($projectRoot, $TemplateDirectory) }
    [ArmCadBuilder]::Reopen($projectRoot)
} catch {
    if ($_.Exception.InnerException) { Write-Output $_.Exception.InnerException.ToString() }
    throw
}
