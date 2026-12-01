param(
    [string] $SolidWorksHome = '',
    [string] $AssemblyPath = '',
    [string] $OutputStep = ''
)

$ErrorActionPreference = 'Stop'
if ($PSVersionTable.PSEdition -ne 'Desktop') {
    $classic = Join-Path $env:WINDIR 'System32\WindowsPowerShell\v1.0\powershell.exe'
    $fwdArgs = @('-NoProfile', '-STA', '-File', $PSCommandPath)
    if ($SolidWorksHome) { $fwdArgs += @('-SolidWorksHome', $SolidWorksHome) }
    if ($AssemblyPath) { $fwdArgs += @('-AssemblyPath', $AssemblyPath) }
    if ($OutputStep) { $fwdArgs += @('-OutputStep', $OutputStep) }
    & $classic @fwdArgs
    exit $LASTEXITCODE
}

$repoRoot = (Get-Item -LiteralPath $PSScriptRoot).Parent.FullName
if (-not $AssemblyPath) {
    $AssemblyPath = Join-Path $repoRoot 'stages\SixAxisArm-J1J6Grip-Drives\CAD\SixAxisArm_AllDrives.SLDASM'
}
if (-not $OutputStep) {
    $OutputStep = Join-Path $repoRoot 'cad\SixAxisArm_AllDrives.STEP'
}
if (-not $SolidWorksHome) {
    $candidates = @($env:SOLIDWORKS_HOME)
    foreach ($regPath in @(
        'Registry::HKEY_CLASSES_ROOT\CLSID\{afbec3b2-b1a6-4908-b608-d97d2aab5498}\LocalServer32',
        'Registry::HKEY_LOCAL_MACHINE\SOFTWARE\SolidWorks\SOLIDWORKS 2024\Setup'
    )) {
        if (Test-Path $regPath) {
            $props = Get-ItemProperty -Path $regPath -ErrorAction SilentlyContinue
            if ($props.'(default)') {
                $exe = ($props.'(default)' -replace '^"|"$| /r$', '').Trim()
                if ($exe -like '*\SLDWORKS.exe') { $candidates += (Split-Path -Parent $exe) }
            }
            if ($props.'SolidWorks Folder') { $candidates += $props.'SolidWorks Folder' }
        }
    }
    $candidates += @(
        'C:\Program Files\SOLIDWORKS Corp\SOLIDWORKS',
        'D:\Program Files\SOLIDWORKS Corp\SOLIDWORKS'
    )
    $candidates = $candidates | Where-Object { $_ -and (Test-Path (Join-Path $_ 'api\redist\SolidWorks.Interop.sldworks.dll')) }
    if (-not $candidates) {
        throw 'Cannot locate SolidWorks installation. Pass -SolidWorksHome or set $env:SOLIDWORKS_HOME.'
    }
    $SolidWorksHome = @($candidates)[0]
}

if (-not (Test-Path $AssemblyPath)) { throw "Assembly not found: $AssemblyPath" }
$outDir = Split-Path -Parent $OutputStep
if (-not (Test-Path $outDir)) { New-Item -ItemType Directory -Path $outDir | Out-Null }

$interop = Join-Path $SolidWorksHome 'api\redist'
$swDll = Join-Path $interop 'SolidWorks.Interop.sldworks.dll'
$constDll = Join-Path $interop 'SolidWorks.Interop.swconst.dll'

$code = @'
using System;
using System.Diagnostics;
using System.IO;
using System.Runtime.InteropServices;
using System.Threading;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

public static class StepExporter
{
    public static void Export(string swHome, string assemblyPath, string outputStep)
    {
        ISldWorks app = null;
        Process proc = null;
        bool startedNew = false;
        try
        {
            app = (ISldWorks)Marshal.GetActiveObject("SldWorks.Application");
        }
        catch (COMException)
        {
            var psi = new ProcessStartInfo(Path.Combine(swHome, "SLDWORKS.exe"), "/r");
            proc = Process.Start(psi);
            startedNew = true;
            DateTime deadline = DateTime.UtcNow.AddSeconds(60);
            while (DateTime.UtcNow < deadline)
            {
                Thread.Sleep(1000);
                try
                {
                    app = (ISldWorks)Marshal.GetActiveObject("SldWorks.Application");
                    break;
                }
                catch (COMException)
                {
                    if (proc != null && proc.HasExited)
                        throw new InvalidOperationException("SLDWORKS.exe exited prematurely with code " + proc.ExitCode);
                }
            }
            if (app == null)
            {
                if (proc != null && !proc.HasExited) proc.Kill();
                throw new TimeoutException("Timed out waiting for SldWorks.Application COM registration.");
            }
            Thread.Sleep(2000);
        }

        IModelDoc2 doc = null;
        try
        {
            int errs = 0, warns = 0;
            int opts = (int)(swOpenDocOptions_e.swOpenDocOptions_Silent | swOpenDocOptions_e.swOpenDocOptions_ReadOnly);
            doc = app.OpenDoc6(assemblyPath, (int)swDocumentTypes_e.swDocASSEMBLY, opts, "", ref errs, ref warns);
            if (doc == null)
                throw new InvalidOperationException("OpenDoc6 failed with error code " + errs);

            app.SetUserPreferenceIntegerValue((int)swUserPreferenceIntegerValue_e.swStepAP, 214);
            int saveErr = 0, saveWarn = 0;
            bool ok = doc.Extension.SaveAs(
                outputStep,
                (int)swSaveAsVersion_e.swSaveAsCurrentVersion,
                (int)swSaveAsOptions_e.swSaveAsOptions_Silent,
                null, ref saveErr, ref saveWarn);
            if (!ok)
                ok = doc.SaveAs4(outputStep, (int)swSaveAsVersion_e.swSaveAsCurrentVersion, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, ref saveErr, ref saveWarn);
            if (!ok || !File.Exists(outputStep))
                throw new InvalidOperationException(string.Format("STEP SaveAs failed (err={0}, warn={1})", saveErr, saveWarn));
        }
        finally
        {
            if (doc != null)
            {
                string title = doc.GetTitle();
                if (!string.IsNullOrEmpty(title)) app.CloseDoc(title);
            }
            if (startedNew && app != null)
            {
                try { app.ExitApp(); } catch {}
                Thread.Sleep(2000);
                if (proc != null && !proc.HasExited)
                {
                    try { proc.Kill(); } catch {}
                }
            }
        }
    }
}
'@

Add-Type -Path $swDll
Add-Type -Path $constDll
Add-Type -TypeDefinition $code -ReferencedAssemblies @($swDll, $constDll)
[StepExporter]::Export($SolidWorksHome, $AssemblyPath, $OutputStep)
$info = Get-Item -LiteralPath $OutputStep
Write-Output ("[STEP] Exported {0} ({1:N2} MB)" -f $info.FullName, ($info.Length / 1MB))
