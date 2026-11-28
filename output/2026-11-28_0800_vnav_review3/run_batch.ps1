# VNAV review-3 fix sprint: rerun of the path-mode experiments (PowerShell, from the repository root):
#   . .\scripts\vsenv.ps1; .\output\2026-11-28_0800_vnav_review3\run_batch.ps1
# vnav/<scenario>/{path,speed}: the runs of batch 2026-11-28_0515_vnav_path (strangetide fly --optimize)
# warm/<case>: the cases of batch 2026-11-28_0541_warm_start (strangetide replan)
$ErrorActionPreference = "Continue"
$batch = "output\2026-11-28_0800_vnav_review3"
$exe = "build\windows-release\strangetide.exe"
if (-not $env:STRANGETIDE_AIRAC_DIR) { $env:STRANGETIDE_AIRAC_DIR = "D:\project-strangetide\airac\airac" }
$scenarios = "sgn_han_b738", "partial_descent", "partial_hold", "partial_climb", "partial_two_points",
             "constraints_forms", "constraints_soft_rta", "constraints_soft_altitude"
foreach ($s in $scenarios) {
    foreach ($mode in "path", "speed") {
        $out = "$batch\vnav\$s\$mode"
        New-Item -ItemType Directory -Force $out | Out-Null
        $t0 = Get-Date
        & $exe fly "data\scenarios\$s.json" --optimize --descent-mode $mode --out $out *> "$out\run.log"
        $code = $LASTEXITCODE
        $wall = ((Get-Date) - $t0).TotalSeconds
        Add-Content "$out\run.log" ("`nprocess wall {0:N2} s, exit {1}" -f $wall, $code)
        Write-Host ("{0,-28} {1,-6} {2,6:N1} s exit {3}" -f $s, $mode, $wall, $code)
    }
}
$w = "output\2026-11-28_0541_warm_start"
$cases = @(
    @{ name = 'direct_to_path';  before = "$w\sgn_han_before.json"; after = "$w\sgn_han_dct.json";  mode = 'path';  extra = @('--restart-at', '1200') },
    @{ name = 'direct_to_speed'; before = "$w\sgn_han_before.json"; after = "$w\sgn_han_dct.json";  mode = 'speed'; extra = @('--restart-at', '1200') },
    @{ name = 'hold_path';       before = "$w\sgn_han_before.json"; after = "$w\sgn_han_hold.json"; mode = 'path';  extra = @() },
    @{ name = 'hold_speed';      before = "$w\sgn_han_before.json"; after = "$w\sgn_han_hold.json"; mode = 'speed'; extra = @() },
    @{ name = 'rta_minus120_path';  before = "$w\sgn_han_rta.json"; after = "$w\sgn_han_rta_minus120.json"; mode = 'path';  extra = @() },
    @{ name = 'rta_minus120_speed'; before = "$w\sgn_han_rta.json"; after = "$w\sgn_han_rta_minus120.json"; mode = 'speed'; extra = @() },
    @{ name = 'new_forecast_path';  before = 'data\scenarios\sgn_han_b738.json'; after = 'data\scenarios\sgn_han_b738_gfs.json'; mode = 'path'; extra = @() }
)
foreach ($c in $cases) {
    $dir = "$batch\warm\$($c.name)"
    New-Item -ItemType Directory -Force $dir | Out-Null
    $cargs = @('replan', $c.before, $c.after, '--descent-mode', $c.mode, '--out', $dir) + $c.extra
    & $exe @cargs *> "$dir\run.log"
    Write-Host "$($c.name): exit $LASTEXITCODE"
}
