# Native (non-ROS) build for tunnel_nav_core.
#
# Why not CMake/ninja here: the deliverable directory name contains non-ASCII
# characters ("新建文件夹"). ninja and mingw32-make fail to enumerate such paths
# on Windows, and g++ mangles absolute non-ASCII paths passed to ld. This script
# therefore calls g++ from the workspace root with *relative* paths, which works.
# Use CMakeLists.txt when the checkout path is pure ASCII (Linux, colcon).
param(
  [string]$BuildDir = "build_native",
  [string]$Cxx = "g++",
  [switch]$Verbose
)

$ErrorActionPreference = "Stop"
Push-Location $PSScriptRoot
try {
  $pkg = "src/tunnel_nav_core"
  New-Item -ItemType Directory -Force -Path $BuildDir | Out-Null
  $common = @("-std=c++17", "-O2", "-Wall", "-Wextra", "-Wno-unused-parameter", "-I", "$pkg/include")
  $lib = Get-ChildItem -Path "$pkg/src" -Filter *.cpp | ForEach-Object { "$pkg/src/$($_.Name)" }

  function Build-Target([string]$name, [string]$main) {
    if ($Verbose) { Write-Host "==> $name" }
    & $Cxx @common @lib $main -o "$BuildDir/$name.exe"
    if ($LASTEXITCODE -ne 0) { throw "build failed: $name" }
  }

  Build-Target "tunnel_nav_selftest" "$pkg/test/test_core.cpp"
  Build-Target "tunnel_nav_bench" "$pkg/bench/bench_core.cpp"
  Build-Target "tunnel_nav_cli" "$pkg/tools/tunnel_nav_cli.cpp"

  # easynav_tunnel: the ROS-free half (bore parsing + rasterisation) has a plain
  # main() test, so the bore numbers are checkable on a machine without ROS.
  # TUNNEL_NAV_SOURCE_DIR is relative on purpose: the checkout may sit under a
  # non-ASCII or space-bearing path, which g++ mangling cannot take.
  $epkg = "src/easynav_tunnel"
  & $Cxx "-std=c++17" "-O2" "-Wall" "-Wextra" "-Wno-unused-parameter" `
    "-I" "$epkg/include" "-DTUNNEL_NAV_SOURCE_DIR=." `
    "$epkg/src/bore_mask.cpp" "$epkg/test/test_bore_mask.cpp" `
    -o "$BuildDir/easynav_tunnel_selftest.exe"
  if ($LASTEXITCODE -ne 0) { throw "build failed: easynav_tunnel_selftest" }
  Write-Host "built 4 targets into $BuildDir/"
} finally {
  Pop-Location
}
