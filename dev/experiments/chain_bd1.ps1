$env:PYTHONUTF8 = "1"
Remove-Item Env:SAR_PRISTINE_DIR -ErrorAction SilentlyContinue
$root = "$env:USERPROFILE\projects\sar"
$o = "$root\sar-env\_eval"
$sol = "$root\sar-env\controllers\proposed_solution"
while ($true) {
    $l = Get-Content "$o\q_parN.log" -Tail 6
    if (($l -match 'done b180_').Count -gt 0 -and ($l[-1] -match 'all done')) { break }
    Start-Sleep 30
}
Start-Sleep 20
Copy-Item "$sol\flyover_dr.py" "$root\_scratch\flyover_dr_v2_backup.py" -Force
[IO.File]::WriteAllBytes("$sol\flyover_dr.py", [IO.File]::ReadAllBytes("$root\_scratch\flyover_dr_v3.py"))
Copy-Item "$root\_scratch\ps_bd1.py" "$sol\proposed_solution.py" -Force
Set-Location "$root\sar-env"
& .venv\Scripts\python.exe -X utf8 -u controllers\proposed_solution\dev\tools\make_pristine.py small medium large --force *> "$root\_scratch\pristine_build_bd1.txt"
foreach ($w in "small","medium","large") { "[chain] bd1 pristine $w $(Get-Date -Format HH:mm:ss): csv " + ((Get-Content "$o\pristine\$w\victim_location_estimates.csv") -join ' | ') + " shapes " + (Test-Path "$o\pristine\$w\victim_shapes.json") | Out-File "$o\q_parN.log" -Append }
Remove-Item "$o\q_parN.done" -ErrorAction SilentlyContinue
& "$root\_scratch\parN.ps1" -Jobs "$root\_scratch\jobs36.txt" -MissionS 180
