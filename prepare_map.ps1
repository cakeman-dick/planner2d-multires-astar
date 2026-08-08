param(
  [switch]$Force
)

$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
$Data = Join-Path $Root "planner2d_handoff_20260717\data"
$Generator = Join-Path $Root "planner2d_handoff_20260717\tools\generate_real_golf_pointcloud2.py"
$Required = @(
  "boundary_xy_real2.csv",
  "golf_area_stats_real2.csv",
  "golf_course_real_preview2.png",
  "golf_obstacle_pointcloud_real2.ply",
  "golf_walkable_mask_real2.pgm"
)

$Missing = @($Required | Where-Object { -not (Test-Path (Join-Path $Data $_)) })
if (-not $Force -and $Missing.Count -eq 0) {
  Write-Host "Map products already exist. Use -Force to regenerate them."
  exit 0
}

python -c "import numpy; import PIL"
if ($LASTEXITCODE -ne 0) {
  throw "Missing Python packages. Run: python -m pip install -r requirements.txt"
}

python $Generator
if ($LASTEXITCODE -ne 0) {
  throw "Map generation failed with exit code $LASTEXITCODE"
}

foreach ($Name in $Required) {
  if (-not (Test-Path (Join-Path $Data $Name))) {
    throw "Map generator did not create $Name"
  }
}

Write-Host "Current real2 map products are ready."

