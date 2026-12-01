param(
    [ValidateSet('Geometry','Build','Verify')] [string]$Mode='Build',
    [string]$SolidWorksHome='',
    [string]$TemplateDirectory=''
)
$ErrorActionPreference='Stop'
if ($PSVersionTable.PSEdition -ne 'Desktop') {
    $classic = Join-Path $env:WINDIR 'System32\WindowsPowerShell\v1.0\powershell.exe'
    $fwdArgs = @('-NoProfile', '-STA', '-File', $PSCommandPath, '-Mode', $Mode)
    if ($SolidWorksHome) { $fwdArgs += @('-SolidWorksHome', $SolidWorksHome) }
    if ($TemplateDirectory) { $fwdArgs += @('-TemplateDirectory', $TemplateDirectory) }
    & $classic @fwdArgs
    exit $LASTEXITCODE
}
$root = Split-Path -Parent $PSScriptRoot
$workspace = Split-Path -Parent $root
. (Join-Path (Split-Path -Parent $workspace) 'tools\Resolve-SolidWorks.ps1')
$swPaths = Resolve-SolidWorksPaths -SolidWorksHome $SolidWorksHome -TemplateDirectory $TemplateDirectory
$interop = $swPaths.InteropDirectory
$refs = @((Join-Path $interop 'SolidWorks.Interop.sldworks.dll'),(Join-Path $interop 'SolidWorks.Interop.swconst.dll'))
foreach ($item in $refs) { Add-Type -Path $item }
Add-Type -AssemblyName System.Web.Extensions
Add-Type -AssemblyName System.Drawing
$refs += [System.Web.Script.Serialization.JavaScriptSerializer].Assembly.Location
$refs += [System.Drawing.Image].Assembly.Location
Add-Type -Path @((Join-Path $workspace 'SixAxisArm-J2\source\SharedCad.cs'),(Join-Path $PSScriptRoot 'IntegratedCad.cs')) -ReferencedAssemblies $refs
try {
    [ArmCadBuilder]::Integrate($root,$swPaths.TemplateDirectory,$Mode)
} catch {
    if ($_.Exception.InnerException) { Write-Output $_.Exception.InnerException.ToString() }
    throw
}
