# Test PC formatu pakietow glosowych (bez Codec2)
$env:PATH = "C:\msys64\mingw64\bin;" + $env:PATH
Set-Location $PSScriptRoot
g++ -std=gnu++17 -O2 -Wall -I ..\include -o test_voice_proto.exe test_voice.cpp ..\src\voice_proto.cpp
