function Resolve-SolidWorksPaths {
    param(
        [string] $SolidWorksHome = '',
        [string] $TemplateDirectory = ''
    )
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
    if (-not $TemplateDirectory) {
        $tplCandidates = @($env:SOLIDWORKS_TEMPLATES)
        $tplCandidates += (Get-ChildItem 'C:\ProgramData\SOLIDWORKS\SOLIDWORKS 20*\templates' -Directory -ErrorAction SilentlyContinue |
            Sort-Object FullName -Descending | ForEach-Object { $_.FullName })
        $tplCandidates += @(Join-Path $SolidWorksHome 'lang\english\tutorial')
        $tplCandidates = $tplCandidates | Where-Object { $_ -and (Test-Path $_) }
        if (-not $tplCandidates) {
            throw 'Cannot locate SolidWorks template directory. Pass -TemplateDirectory or set $env:SOLIDWORKS_TEMPLATES.'
        }
        $TemplateDirectory = @($tplCandidates)[0]
    }
    return [PSCustomObject]@{
        SolidWorksHome    = $SolidWorksHome
        TemplateDirectory = $TemplateDirectory
        InteropDirectory  = (Join-Path $SolidWorksHome 'api\redist')
    }
}
