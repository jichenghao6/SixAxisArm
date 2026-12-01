param(
    [string] $SolidWorksHome = '',
    [string] $TemplateDirectory = '',
    [ValidateSet('Build','Reuse','Verify','Probe','Motion','BeltDiagnostic','BeltRepair','BeltVerify')] [string] $Mode = 'Build',
    [string] $Refresh = '',
    [int] $ResetTaskPid = 0
)

$ErrorActionPreference = 'Stop'
if ($PSVersionTable.PSEdition -ne 'Desktop') {
    $classic = Join-Path $env:WINDIR 'System32\WindowsPowerShell\v1.0\powershell.exe'
    $argsForClassic = @('-NoProfile','-STA','-File',$PSCommandPath,'-Mode',$Mode)
    if ($SolidWorksHome) { $argsForClassic += @('-SolidWorksHome',$SolidWorksHome) }
    if ($TemplateDirectory) { $argsForClassic += @('-TemplateDirectory',$TemplateDirectory) }
    if ($Refresh) { $argsForClassic += @('-Refresh',$Refresh) }
    if ($ResetTaskPid) { $argsForClassic += @('-ResetTaskPid',$ResetTaskPid) }
    & $classic @argsForClassic
    exit $LASTEXITCODE
}

$root = Split-Path -Parent $PSScriptRoot
. (Join-Path (Split-Path -Parent (Split-Path -Parent $root)) 'tools\Resolve-SolidWorks.ps1')
$swPaths = Resolve-SolidWorksPaths -SolidWorksHome $SolidWorksHome -TemplateDirectory $TemplateDirectory
$interop = $swPaths.InteropDirectory
$TemplateDirectory = $swPaths.TemplateDirectory
$references = @((Join-Path $interop 'SolidWorks.Interop.sldworks.dll'), (Join-Path $interop 'SolidWorks.Interop.swconst.dll'))
foreach ($library in $references) { Add-Type -Path $library }
Add-Type -AssemblyName System.Web.Extensions
Add-Type -AssemblyName System.Drawing
$references += [System.Web.Script.Serialization.JavaScriptSerializer].Assembly.Location
$references += [System.Drawing.Image].Assembly.Location
Add-Type -Path @((Join-Path $PSScriptRoot 'SharedCad.cs'), (Join-Path $PSScriptRoot 'ShoulderCad.cs'),
    (Join-Path $PSScriptRoot 'BeltKinematics.cs')) -ReferencedAssemblies $references
$root = Split-Path -Parent $PSScriptRoot
try {
    if ($ResetTaskPid) { [ArmCadBuilder]::ResetEmptyShoulderSession($ResetTaskPid) }
    [ArmCadBuilder]::Shoulder($root, $TemplateDirectory, $Mode, $Refresh)
} catch {
    if ($_.Exception.InnerException) { Write-Output $_.Exception.InnerException.ToString() }
    throw
}
