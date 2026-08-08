$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $Root

g++ -std=c++17 -O3 -DNDEBUG -march=x86-64-v3 -flto -Iinclude `
  src\line_of_sight.cpp src\lazy_theta_grid.cpp src\metrics.cpp `
  src\multi_resolution_theta.cpp src\scenario.cpp src\sparse_grid_map.cpp `
  tools\pointcloud_batch.cpp -lpsapi -o pointcloud_batch.exe

if (Test-Path latest_results) {
  Remove-Item -Recurse -Force latest_results
}
New-Item -ItemType Directory latest_results | Out-Null

$Process = Start-Process .\pointcloud_batch.exe `
  -ArgumentList "latest_results" -PassThru -NoNewWindow `
  -RedirectStandardOutput latest_results\stdout.txt `
  -RedirectStandardError latest_results\stderr.txt
Start-Sleep -Milliseconds 100
$Process.ProcessorAffinity = 1
$Process.WaitForExit()
if ($Process.ExitCode -ne 0 -and -not (Test-Path latest_results\results_31_queries.csv)) {
  throw "pointcloud_batch failed with exit code $($Process.ExitCode)"
}

python tools\make_query_viewer.py latest_results

Write-Host "Report: $Root\latest_results\index.html"
Write-Host "Query viewer: $Root\latest_results\query_viewer.html"
