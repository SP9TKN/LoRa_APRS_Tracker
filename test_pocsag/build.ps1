# Testy POCSAG na PC (bez sprzetu): g++ z MSYS2.  .\build.ps1 [plus|pro]  (domyslnie plus)
param([string]$wariant = "plus")
$env:PATH = "C:\msys64\mingw64\bin;" + $env:PATH
Set-Location $PSScriptRoot
$dir = if ($wariant -eq "pro") { "ttgo_t_deck_pro" } else { "ttgo_t_deck_plus" }
g++ -std=gnu++17 -O1 -Wall -Wno-unused-function -I stubs -I ..\include -I ..\variants\$dir -o "test_pocsag_$wariant.exe" test_pocsag.cpp
