# SGN–HAN simulator comparison

Both runs used the checked-in SGN–HAN scenario with path changes for this batch and the indicated aircraft package. The build was `build/windows-release/strangetide.exe`. The route uses the workspace AIRAC cycle.

```powershell
$batch = 'output/2026-11-28_0345_b737_800_fidelity'
foreach ($model in 'prior', 'fidel') {
    build/windows-release/strangetide.exe fly "$batch/sgn_han_$model.json" --optimize --out "$batch/sgn_han_$model"
}
```

| Aircraft | Baseline | Replay-verified fuel | Replay-verified elapsed time |
| --- | --- | ---: | ---: |
| [Prior run](sgn_han_prior.log) | 1 speed-persistence violation | 4,351.6 kg | 7,050.2 s |
| [Fidelity run](sgn_han_fidel.log) | 2 speed-persistence violations | 4,361.3 kg | 7,263.0 s |

The fidelity run loaded `B738-FIDEL@1.0.0`. Its selected candidate reached NB361 with all margins satisfied and passed independent integration replay. Both optimizers selected FL350/M.74 with their own descent schedule and configuration sequence. The elapsed-time and fuel differences include those schedule changes.
