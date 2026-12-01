param(
    [ValidateSet('Build','Verify','Refresh')] [string]$Mode='Build',
    [string]$Refresh='',
    [string]$SolidWorksHome='',
    [string]$TemplateDirectory=''
)
$ErrorActionPreference='Stop'
if ($PSVersionTable.PSEdition -ne 'Desktop') {
    $classic=Join-Path $env:WINDIR 'System32\WindowsPowerShell\v1.0\powershell.exe'
    $fwdArgs=@('-NoProfile', '-STA', '-File', $PSCommandPath, '-Mode', $Mode)
    if ($Refresh) { $fwdArgs += @('-Refresh', $Refresh) }
    if ($SolidWorksHome) { $fwdArgs += @('-SolidWorksHome', $SolidWorksHome) }
    if ($TemplateDirectory) { $fwdArgs += @('-TemplateDirectory', $TemplateDirectory) }
    & $classic @fwdArgs
    exit $LASTEXITCODE
}
$root=Split-Path -Parent $PSScriptRoot
$workspace=Split-Path -Parent $root
$legacy=Join-Path $workspace 'SixAxisArm-J2\source'
$support=Join-Path $workspace 'SixAxisArm-J2-InputSupport\source'
$driveLayout=Join-Path $workspace 'SixAxisArm-J2-DriveLayout\source'
$gt3=Join-Path $workspace 'SixAxisArm-J2-GT3\source'
. (Join-Path (Split-Path -Parent $workspace) 'tools\Resolve-SolidWorks.ps1')
$swPaths=Resolve-SolidWorksPaths -SolidWorksHome $SolidWorksHome -TemplateDirectory $TemplateDirectory
$interop=$swPaths.InteropDirectory
$refs=@((Join-Path $interop 'SolidWorks.Interop.sldworks.dll'),(Join-Path $interop 'SolidWorks.Interop.swconst.dll'))
foreach ($file in $refs) { Add-Type -Path $file }
Add-Type -AssemblyName System.Web.Extensions
Add-Type -AssemblyName System.Drawing
$refs += [System.Web.Script.Serialization.JavaScriptSerializer].Assembly.Location
$refs += [System.Drawing.Image].Assembly.Location
Add-Type -Path @((Join-Path $legacy 'SharedCad.cs'),(Join-Path $legacy 'ShoulderCad.cs'),
    (Join-Path $legacy 'BeltKinematics.cs'),(Join-Path $support 'InputSupportCad.cs'),
    (Join-Path $driveLayout 'DriveLayoutCad.cs'),(Join-Path $gt3 'Gt3Cad.cs'),
    (Join-Path $PSScriptRoot 'J345Cad.cs')) -ReferencedAssemblies $refs
try {
    [ArmCadBuilder]::J345Layout($root,$swPaths.TemplateDirectory,$Mode,$Refresh)
} catch {
    if ($_.Exception.InnerException) { Write-Output $_.Exception.InnerException.ToString() }
    throw
}
