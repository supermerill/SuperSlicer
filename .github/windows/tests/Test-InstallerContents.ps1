param(
    [Parameter(Mandatory = $true)][string]$WorkDirectory,
    [string]$WixDirectory = ''
)

# Windows-only fixture test of Test-InstallerPayload.ps1. Requires WiX v3 and Python.
# Builds small MSIs from the real WiX template with fake binaries; installs nothing.
$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest
Add-Type -AssemblyName System.IO.Compression.FileSystem

if (-not $WixDirectory) { $WixDirectory = Split-Path (Get-Command light.exe).Source -Parent }
$repository = (Resolve-Path -LiteralPath "$PSScriptRoot/../../..").Path
$checker = Join-Path $PSScriptRoot '../Test-InstallerPayload.ps1'
New-Item -ItemType Directory -Path $WorkDirectory | Out-Null
$WorkDirectory = (Resolve-Path -LiteralPath $WorkDirectory).Path
$version = '2.7.63.12'
$cases = 0

function New-Package([string]$Path) {
    New-Item -ItemType Directory -Path "$Path/mesa", "$Path/resources" | Out-Null
    # A real executable for the shortcut icon; the other binaries only need distinct bytes.
    Copy-Item -LiteralPath "$env:windir/System32/where.exe" -Destination "$Path/superslicer.exe"
    foreach ($name in 'superslicer_console.exe', 'superslicer-gcodeviewer.exe', 'Slic3r.dll', 'OCCTWrapper.dll', 'mesa/opengl32.dll') {
        Set-Content -LiteralPath "$Path/$name" -Value "fixture $name" -Encoding ASCII
    }
    Set-Content -LiteralPath "$Path/resources/profile.ini" -Value '[fixture]' -Encoding ASCII
    '{\rtf1\ansi Fixture license. Not for distribution.}' | Set-Content -LiteralPath "$Path/LICENSE.rtf" -Encoding ASCII
}

function New-Msi([string]$Package, [string]$Output) {
    $directory = Split-Path $Output -Parent
    & python -B "$repository/.github/scripts/windows_package.py" wxs --template "$repository/src/platform/msw/winInstaller.wxs.in" `
        --version-file "$repository/version.inc" --output "$directory/winInstaller.wxs" | Out-Null
    if ($LASTEXITCODE -ne 0) { throw 'WiX source rendering failed' }
    & "$WixDirectory/heat.exe" dir $Package -dr INSTALLFOLDER -cg Package -gg -sreg -srd -var var.SourceDir -out "$directory/files.wxs" -sfrag | Out-Null
    if ($LASTEXITCODE -ne 0) { throw 'Fixture harvest failed' }
    & "$WixDirectory/candle.exe" "-dSourceDir=$Package" "-dInstallerVersion=$version" '-dReleaseSuffix=-Payload-Test' `
        "$directory/winInstaller.wxs" "$directory/files.wxs" -out "$directory/" | Out-Null
    if ($LASTEXITCODE -ne 0) { throw 'Fixture compilation failed' }
    & "$WixDirectory/light.exe" -b $Package -ext "$WixDirectory/WixUIExtension.dll" "$directory/winInstaller.wixobj" "$directory/files.wixobj" `
        -o $Output -spdb -sval -sw1076 | Out-Null
    if ($LASTEXITCODE -ne 0) { throw 'Fixture linking failed' }
}

function Test-LegacyUpgrade([string]$Msi) {
    # Exercise the compiled MSI conditions and property assignments, without
    # running an install sequence or removing any products from the machine.
    $installer = New-Object -ComObject WindowsInstaller.Installer
    $installer.UILevel = 2
    $database = $installer.OpenDatabase($Msi, 0)
    $session = $null
    function Get-MsiValue([string]$Query) {
        $view = $database.OpenView($Query)
        try {
            [void]$view.Execute()
            $row = $view.Fetch()
            if ($null -eq $row -or $null -ne $view.Fetch()) { throw "Expected one row for $Query" }
            $row.StringData(1)
            [void][Runtime.InteropServices.Marshal]::ReleaseComObject($row)
        } finally {
            [void]$view.Close()
            [void][Runtime.InteropServices.Marshal]::ReleaseComObject($view)
        }
    }
    try {
        $attributes = Get-MsiValue "SELECT ``Attributes`` FROM ``Upgrade`` WHERE ``UpgradeCode`` = '{EE58A199-3C77-4865-BBE9-52B9CBB2BC32}'"
        if (-not ([int]$attributes -band 2)) { throw 'The old UpgradeCode must be detection-only' }
        $conditions = [ordered]@{}
        foreach ($action in 'IncludeLegacySuperSlicer', 'SetINSTALLFOLDER') {
            $type = Get-MsiValue "SELECT ``Type`` FROM ``CustomAction`` WHERE ``Action`` = '$action'"
            if ($type -ne 51) { throw "Expected a property assignment for $action" }
            $conditions[$action] = Get-MsiValue "SELECT ``Condition`` FROM ``InstallExecuteSequence`` WHERE ``Action`` = '$action'"
        }

        $session = $installer.OpenPackage($Msi, 1)
        $public = '{AFD9B705-157F-4D57-8F04-40F308908135}'
        $other = '{47BD63F4-BE18-4E0C-B32E-C36B91810865}'
        $current = '{AF55BE8D-1AC8-417E-9C2B-540E0A60787B}'
        foreach ($case in @(
            @{ Legacy = ''; Current = $current; Remove = $current; Folder = ''; Expected = '' }
            @{ Legacy = $other; Current = ''; Remove = ''; Folder = ''; Expected = '' }
            @{ Legacy = $public; Current = ''; Remove = $public; Folder = ''; Expected = 'C:\Old\' }
            @{ Legacy = "$other;$public"; Current = $current; Remove = "$current;$public"; Folder = 'C:\New\'; Expected = 'C:\New\' }
        )) {
            $session.Property('LEGACY_PRODUCTS') = $case.Legacy
            $session.Property('WIX_UPGRADE_DETECTED') = $case.Current
            $session.Property('LEGACY_INSTALLDIR') = 'C:\Old\'
            $session.Property('INSTALLFOLDER') = $case.Folder
            foreach ($action in $conditions.Keys) {
                $result = $session.EvaluateCondition($conditions[$action])
                if ($result -eq 0) { continue }
                if ($result -ne 1 -or $session.DoAction($action) -ne 1) { throw "Failed to evaluate $action" }
            }
            if ($session.Property('WIX_UPGRADE_DETECTED') -ne $case.Remove -or $session.Property('INSTALLFOLDER') -ne $case.Expected) {
                throw "Incorrect upgrade targets or directory for legacy products '$($case.Legacy)' and current '$($case.Current)'"
            }
        }
        Write-Host 'PASS: only the public 2.7.61.10 MSI joins current upgrade targets; an existing folder takes priority'
    } finally {
        if ($null -ne $session) { [void][Runtime.InteropServices.Marshal]::ReleaseComObject($session) }
        [void][Runtime.InteropServices.Marshal]::ReleaseComObject($database)
        [void][Runtime.InteropServices.Marshal]::ReleaseComObject($installer)
    }
}

function New-Zip([string]$Package, [string]$Output, [string[]]$Roots = @('SuperSlicer_fixture'), [string]$Extra = '') {
    $archive = [IO.Compression.ZipFile]::Open($Output, 'Create')
    try {
        foreach ($root in $Roots) {
            foreach ($file in Get-ChildItem -LiteralPath $Package -Recurse -File) {
                $relative = $file.FullName.Substring($Package.Length + 1).Replace('\', '/')
                [void][IO.Compression.ZipFileExtensions]::CreateEntryFromFile($archive, $file.FullName, "$root/$relative")
            }
        }
        if ($Extra) { [void]$archive.CreateEntry($Extra) }
    } finally { $archive.Dispose() }
}

function Invoke-Checker([string]$Msi, [string]$Package, [string]$Zip = '', [string]$Expected = $version) {
    $script:cases++
    $arguments = @{ PackageDirectory = $Package; Launcher = 'superslicer.exe'; WorkDirectory = Join-Path $WorkDirectory "check-$script:cases" }
    if ($Msi) { $arguments.MsiPath = $Msi; $arguments.ExpectedVersion = $Expected }
    if ($Zip) { $arguments.ZipPath = $Zip }
    & $checker @arguments | Out-Host
}

function Assert-Rejected([scriptblock]$Action, [string]$Pattern, [string]$Description) {
    $message = $null
    try { & $Action } catch { $message = $_.Exception.Message }
    if ($null -eq $message) { throw "Expected rejection: $Description" }
    if ($message -notmatch $Pattern) { throw "Rejected '$Description' for another reason: $message" }
    Write-Host "PASS: rejects $Description"
}

$package = Join-Path $WorkDirectory 'package'
New-Package $package
New-Item -ItemType Directory -Path "$WorkDirectory/msi" | Out-Null
$msi = Join-Path $WorkDirectory 'msi/SuperSlicer_fixture.msi'
New-Msi $package $msi
Test-LegacyUpgrade $msi
$zip = Join-Path $WorkDirectory 'portable.zip'
New-Zip $package $zip
Invoke-Checker $msi $package $zip

Assert-Rejected { Invoke-Checker $msi $package '' '2.7.63.0' } 'ProductVersion' 'a wrong MSI ProductVersion'

# The package changes after the MSI was built: one modified, one added, one removed binary.
$changed = Join-Path $WorkDirectory 'changed'
Copy-Item -LiteralPath $package -Destination $changed -Recurse
Set-Content -LiteralPath "$changed/Slic3r.dll" -Value 'rebuilt' -Encoding ASCII
Assert-Rejected { Invoke-Checker $msi $changed } 'different: slic3r\.dll' 'a modified binary'
Copy-Item -LiteralPath "$package/Slic3r.dll" -Destination "$changed/Slic3r.dll" -Force
Set-Content -LiteralPath "$changed/mesa/extra.dll" -Value 'extra' -Encoding ASCII
Assert-Rejected { Invoke-Checker $msi $changed } 'missing: mesa/extra\.dll' 'a binary missing from the MSI'
Remove-Item -LiteralPath "$changed/mesa/extra.dll"
Remove-Item -LiteralPath "$changed/mesa/opengl32.dll"
Assert-Rejected { Invoke-Checker $msi $changed } 'unexpected: mesa/opengl32\.dll' 'a binary the package does not have'
Remove-Item -LiteralPath "$changed/OCCTWrapper.dll"
Assert-Rejected { Invoke-Checker $msi $changed } 'no OCCTWrapper\.dll' 'a package without a signed binary'
$hiddenPackage = Join-Path $WorkDirectory 'hidden'
Copy-Item -LiteralPath $package -Destination $hiddenPackage -Recurse
New-Item -ItemType Directory -Path "$hiddenPackage/.cache" | Out-Null
Set-Content -LiteralPath "$hiddenPackage/.cache/plugin.dll" -Value 'hidden' -Encoding ASCII
Assert-Rejected { Invoke-Checker $msi $hiddenPackage } 'hidden path.*\.cache/plugin\.dll' 'a binary under a hidden path'

# Portable ZIP problems.
$badZip = Join-Path $WorkDirectory 'two-roots.zip'
New-Zip $package $badZip @('one', 'two')
Assert-Rejected { Invoke-Checker $msi $package $badZip } 'one root folder' 'a ZIP with two root folders'
$badZip = Join-Path $WorkDirectory 'with-msi.zip'
New-Zip $package $badZip -Extra 'SuperSlicer_fixture/setup.msi'
Assert-Rejected { Invoke-Checker $msi $package $badZip } 'installer' 'a ZIP containing an MSI'
$badZip = Join-Path $WorkDirectory 'traversal.zip'
New-Zip $package $badZip -Extra 'SuperSlicer_fixture/../evil.dll'
Assert-Rejected { Invoke-Checker $msi $package $badZip } 'Unsafe ZIP entry' 'a ZIP path traversal'
$badZip = Join-Path $WorkDirectory 'dot-root.zip'
New-Zip $package $badZip @('.')
Assert-Rejected { Invoke-Checker '' $package $badZip } 'Unsafe ZIP entry' 'a ZIP whose root is "."'
$badZip = Join-Path $WorkDirectory 'trailing-dot.zip'
New-Zip $package $badZip -Extra 'SuperSlicer_fixture/extra.dll.'
Assert-Rejected { Invoke-Checker '' $package $badZip } 'Unsafe ZIP entry' 'a ZIP name that Windows would normalize'
# The ZIP alone can be checked, as for the staged RC release files.
Invoke-Checker '' $package $zip
$otherPackage = Join-Path $WorkDirectory 'other'
Copy-Item -LiteralPath $package -Destination $otherPackage -Recurse
Set-Content -LiteralPath "$otherPackage/superslicer_console.exe" -Value 'other build' -Encoding ASCII
$badZip = Join-Path $WorkDirectory 'other-build.zip'
New-Zip $otherPackage $badZip
Assert-Rejected { Invoke-Checker $msi $package $badZip } 'portable ZIP.*different: superslicer_console\.exe' 'a ZIP from another build'

# An MSI that runs a custom action during administrative extraction is refused before extraction.
$custom = Join-Path $WorkDirectory 'custom/SuperSlicer_custom.msi'
New-Item -ItemType Directory -Path (Split-Path $custom -Parent) | Out-Null
Copy-Item -LiteralPath $msi -Destination $custom
$installer = New-Object -ComObject WindowsInstaller.Installer
$database = $installer.OpenDatabase($custom, 1)
try {
    foreach ($query in "INSERT INTO ``CustomAction`` (``Action``, ``Type``, ``Source``, ``Target``) VALUES ('FixtureAction', 51, 'FixtureProperty', '1')",
                       "INSERT INTO ``AdminExecuteSequence`` (``Action``, ``Sequence``) VALUES ('FixtureAction', 1450)") {
        $view = $database.OpenView($query)
        [void]$view.Execute()
        [void]$view.Close()
        [void][Runtime.InteropServices.Marshal]::ReleaseComObject($view)
    }
    [void]$database.Commit()
} finally {
    [void][Runtime.InteropServices.Marshal]::ReleaseComObject($database)
    [void][Runtime.InteropServices.Marshal]::ReleaseComObject($installer)
    # Close the write handle before the checker opens the database.
    [GC]::Collect()
    [GC]::WaitForPendingFinalizers()
}
Assert-Rejected { Invoke-Checker $custom $package } 'custom actions.*FixtureAction' 'a custom action in the administrative sequence'

Write-Host "All installer contents checks passed ($script:cases checker runs). Nothing installed."
