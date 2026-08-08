$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $Root

& (Join-Path $Root "..\prepare_map.ps1")

$Warmups = 5
$Repetitions = 30
$Build = "build"
$Results = "latest_results"
New-Item -ItemType Directory -Force $Build | Out-Null
if (Test-Path $Results) {
  Get-ChildItem -LiteralPath $Results -Force | Remove-Item -Recurse -Force
} else {
  New-Item -ItemType Directory $Results | Out-Null
}

$Variants = @(
  @{ Name = "baseline"; Directory = "planner2d_astar_baseline" },
  @{ Name = "B_edge_cache"; Directory = "planner2d_experiment_b_edge_cache" },
  @{ Name = "C_ALT"; Directory = "planner2d_experiment_c_alt" },
  @{ Name = "D_overlay_adjacency"; Directory = "planner2d_experiment_d_overlay_adjacency" }
)

foreach ($Variant in $Variants) {
  $Source = "..\$($Variant.Directory)"
  $Exe = "$Build\$($Variant.Name).exe"
  g++ -std=c++17 -O3 -DNDEBUG -march=x86-64-v3 -flto `
    "-I$Source\include" `
    "$Source\src\line_of_sight.cpp" `
    "$Source\src\lazy_theta_grid.cpp" `
    "$Source\src\metrics.cpp" `
    "$Source\src\multi_resolution_theta.cpp" `
    "$Source\src\scenario.cpp" `
    "$Source\src\sparse_grid_map.cpp" `
    "tools\benchmark_planner.cpp" `
    -lpsapi -o $Exe
  if ($LASTEXITCODE -ne 0) { throw "Build failed: $($Variant.Name)" }

  $Csv = Join-Path $Results "$($Variant.Name)_samples.csv"
  $Stdout = Join-Path $Results "$($Variant.Name)_stdout.txt"
  $Stderr = Join-Path $Results "$($Variant.Name)_stderr.txt"
  $Process = Start-Process $Exe `
    -ArgumentList @($Csv, $Variant.Name, $Warmups, $Repetitions) `
    -PassThru -NoNewWindow -RedirectStandardOutput $Stdout `
    -RedirectStandardError $Stderr
  Start-Sleep -Milliseconds 100
  $Process.ProcessorAffinity = 1
  $Process.WaitForExit()
  $Process.Refresh()
  if (($null -ne $Process.ExitCode -and $Process.ExitCode -ne 0) -or
      -not (Test-Path $Csv)) {
    throw "Benchmark failed: $($Variant.Name), exit $($Process.ExitCode)"
  }
}

python tools\analyze_benchmark.py $Results
if ($LASTEXITCODE -ne 0) { throw "Analysis failed" }
Write-Host "Comparison: $Results\comparison.html"
