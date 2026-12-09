$env:PYTHONUTF8 = "1"
Remove-Item Env:SAR_PRISTINE_DIR -ErrorAction SilentlyContinue
Remove-Item Env:SAR_LARGE_FIX -ErrorAction SilentlyContinue
$root = "$env:USERPROFILE\projects\sar"
$o = "$root\sar-env\_eval"
Remove-Item "$o\q_parN.done" -ErrorAction SilentlyContinue
& "$root\_scratch\parN.ps1" -Jobs "$root\_scratch\jobs51.txt" -MissionS 180
Start-Sleep 20
Remove-Item "$o\q_parN.done" -ErrorAction SilentlyContinue
& "$root\_scratch\parN.ps1" -Jobs "$root\_scratch\jobs52.txt" -MissionS 600
