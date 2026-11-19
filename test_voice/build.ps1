# Test PC wiadomosci glosowych: voice_proto + Codec2 (zrodla biblioteki esp32_codec2 kompilowane na PC)
param([string]$codec2 = "$PSScriptRoot\..\lib\esp32_codec2\src")
$env:PATH = "C:\msys64\mingw64\bin;" + $env:PATH
Set-Location $PSScriptRoot
New-Item -ItemType Directory -Force obj | Out-Null
$skip = @("fdmdv_channel.c", "golay23.c", "varicode.c")
$objs = @()
foreach ($f in Get-ChildItem "$codec2\*.c") {
    if ($skip -contains $f.Name) { continue }
    $o = "obj\" + $f.BaseName + ".o"
    if (-not (Test-Path $o) -or (Get-Item $f.FullName).LastWriteTime -gt (Get-Item $o).LastWriteTime) {
        gcc -O2 -w -c -I $codec2 -o $o $f.FullName
    }
    $objs += $o
}
g++ -std=gnu++17 -O2 -Wall -I $codec2 -o test_voice.exe test_voice.cpp ..\src\voice_proto.cpp $objs -lm
