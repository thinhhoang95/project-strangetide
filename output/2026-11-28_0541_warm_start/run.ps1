# Warm-start re-planning batch. From the repository root, after a windows-release build:
#   $env:STRANGETIDE_AIRAC_DIR = '<licensed AIRAC cycle>'   (when it is not in airac/airac)
#   .\output\2026-11-28_0541_warm_start\run.ps1
$ErrorActionPreference = 'Continue'
$exe = '.\build\windows-release\strangetide.exe'
$b = 'output\2026-11-28_0541_warm_start'
$cases = @(
    @{ name = 'direct_to_path';  before = "$b\sgn_han_before.json"; after = "$b\sgn_han_dct.json";  mode = 'path';  extra = @('--restart-at', '1200') },
    @{ name = 'direct_to_speed'; before = "$b\sgn_han_before.json"; after = "$b\sgn_han_dct.json";  mode = 'speed'; extra = @('--restart-at', '1200') },
    @{ name = 'hold_path';       before = "$b\sgn_han_before.json"; after = "$b\sgn_han_hold.json"; mode = 'path';  extra = @() },
    @{ name = 'hold_speed';      before = "$b\sgn_han_before.json"; after = "$b\sgn_han_hold.json"; mode = 'speed'; extra = @() },
    @{ name = 'rta_minus120_path';  before = "$b\sgn_han_rta.json"; after = "$b\sgn_han_rta_minus120.json"; mode = 'path';  extra = @() },
    @{ name = 'rta_minus120_speed'; before = "$b\sgn_han_rta.json"; after = "$b\sgn_han_rta_minus120.json"; mode = 'speed'; extra = @() },
    @{ name = 'new_forecast_path';  before = 'data\scenarios\sgn_han_b738.json'; after = 'data\scenarios\sgn_han_b738_gfs.json'; mode = 'path'; extra = @() }
)
foreach ($c in $cases) {
    $dir = Join-Path $b $c.name
    New-Item -ItemType Directory -Force $dir | Out-Null
    $args = @('replan', $c.before, $c.after, '--descent-mode', $c.mode, '--out', $dir) + $c.extra
    & $exe @args *> (Join-Path $dir 'run.log')
    Write-Host "$($c.name): exit $LASTEXITCODE"
}
