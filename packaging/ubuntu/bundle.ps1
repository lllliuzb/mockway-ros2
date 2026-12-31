# Run after release.sh and print.cjs.
$ErrorActionPreference = "Stop"
$release = Join-Path $PSScriptRoot "../../../Mockway-1.1-Ubuntu-24.04"
$zip = Join-Path $PSScriptRoot "../../../Mockway-ROS2-Jazzy-1.1.0.zip"
$names = @("mockway-ros2_1.1.0-1_ubuntu24.04.run", "mockway-ros2_1.1.0-1_all.deb",
           "Mockway-Control-Manual.html", "Mockway-Control-Manual.pdf", "README.md")
$lines = foreach ($name in $names) {
    $hash = Get-FileHash -Algorithm SHA256 -LiteralPath (Join-Path $release $name)
    "$($hash.Hash.ToLower())  $name"
}
[IO.File]::WriteAllText((Join-Path $release "SHA256SUMS"), ($lines -join "`n") + "`n", [Text.Encoding]::ASCII)
$files = ($names + "SHA256SUMS") | ForEach-Object { Join-Path $release $_ }
Compress-Archive -LiteralPath $files -DestinationPath $zip -Force
Add-Type -AssemblyName System.IO.Compression.FileSystem
$test = [IO.Compression.ZipFile]::OpenRead($zip)
try {
    foreach ($entry in $test.Entries) {
        $stream = $entry.Open()
        try {
            $expected = Get-FileHash -LiteralPath (Join-Path $release $entry.Name)
            $actual = Get-FileHash -InputStream $stream -Algorithm SHA256
            if ($expected.Hash -ne $actual.Hash) { throw "Bad ZIP entry: $($entry.Name)" }
            Write-Output "OK: $($entry.Name)"
        } finally { $stream.Dispose() }
    }
    if ($test.Entries.Count -ne $files.Count) { throw "Missing ZIP entries" }
} finally { $test.Dispose() }
Get-Item -LiteralPath $zip | Select-Object FullName,Length
