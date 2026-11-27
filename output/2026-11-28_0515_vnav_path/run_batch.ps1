# VNAV path vs speed descent, every example scenario (PowerShell, from the repository root):
#   . .\scripts\vsenv.ps1; .\output\2026-11-28_0515_vnav_path\run_batch.ps1
# Each scenario is optimized three times, one after another:
#   path/        this branch, descent_mode path (the default)
#   speed/       this branch, descent_mode speed
#   speed_base/  the base commit 28a991a (built in build/base-src), speed only
$ErrorActionPreference = "Continue"
$batch = "output\2026-11-28_0515_vnav_path"
$new = "build\windows-release\strangetide.exe"
$base = "build\base-src\build\windows-release\strangetide.exe"
$env:STRANGETIDE_AIRAC_DIR = "D:\project-strangetide\airac\airac"
$scenarios = "sgn_han_b738", "partial_descent", "partial_hold", "partial_climb", "partial_two_points",
             "constraints_forms", "constraints_soft_rta", "constraints_soft_altitude"
foreach ($s in $scenarios) {
    foreach ($run in @(@{dir = "path"; exe = $new; mode = "path"}, @{dir = "speed"; exe = $new; mode = "speed"},
                       @{dir = "speed_base"; exe = $base; mode = ""})) {
        $out = "$batch\$s\$($run.dir)"
        New-Item -ItemType Directory -Force $out | Out-Null
        $cmd = @("fly", "data\scenarios\$s.json", "--optimize", "--out", $out)
        if ($run.mode) { $cmd += @("--descent-mode", $run.mode) }
        $t0 = Get-Date
        & $run.exe @cmd *> "$out\run.log"
        $code = $LASTEXITCODE
        $wall = ((Get-Date) - $t0).TotalSeconds
        Add-Content "$out\run.log" ("`nprocess wall {0:N2} s, exit {1}" -f $wall, $code)
        Write-Host ("{0,-28} {1,-11} {2,6:N1} s exit {3}" -f $s, $run.dir, $wall, $code)
    }
}
# Single-prediction latency, first-build target.
& $new bench --runs 40 --descent-mode path *> "$batch\bench_path.log"
& $new bench --runs 40 --descent-mode speed *> "$batch\bench_speed.log"
& $base bench --runs 40 *> "$batch\bench_speed_base.log"
