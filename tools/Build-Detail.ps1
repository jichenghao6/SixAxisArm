param(
    [string] $SolidWorksHome = '',
    [string] $TemplateDirectory = '',
    [switch] $VerifyOnly,
    [switch] $ReuseParts
)

$ErrorActionPreference = 'Stop'
if ($PSVersionTable.PSEdition -ne 'Desktop') {
    $classicPowerShell = Join-Path $env:WINDIR 'System32\WindowsPowerShell\v1.0\powershell.exe'
    $arguments = @('-NoProfile','-STA','-File',$PSCommandPath)
    if ($SolidWorksHome) { $arguments += @('-SolidWorksHome',$SolidWorksHome) }
    if ($TemplateDirectory) { $arguments += @('-TemplateDirectory',$TemplateDirectory) }
    if ($VerifyOnly) { $arguments += '-VerifyOnly' }
    if ($ReuseParts) { $arguments += '-ReuseParts' }
    & $classicPowerShell @arguments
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
foreach ($reference in $references) { Add-Type -Path $reference }
Add-Type -AssemblyName System.Web.Extensions
$references += [System.Web.Script.Serialization.JavaScriptSerializer].Assembly.Location
$sources = @((Join-Path $PSScriptRoot 'BuildArm.cs'), (Join-Path $PSScriptRoot 'BuildDetail.cs'))
Add-Type -Path $sources -ReferencedAssemblies $references
$projectRoot = (Get-Item -LiteralPath $PSScriptRoot).Parent.FullName
try {
    if (-not $VerifyOnly) { [ArmCadBuilder]::BuildDetail($projectRoot, $TemplateDirectory, $ReuseParts.IsPresent) }
    [ArmCadBuilder]::VerifyDetail($projectRoot)
} catch {
    if ($_.Exception.InnerException) { Write-Output $_.Exception.InnerException.ToString() }
    throw
}
