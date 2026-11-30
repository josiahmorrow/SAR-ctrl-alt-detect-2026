$env:PYTHONUTF8 = "1"
Remove-Item Env:SAR_PRISTINE_DIR -ErrorAction SilentlyContinue
Remove-Item Env:SAR_LARGE_FIX -ErrorAction SilentlyContinue
$root = "$env:USERPROFILE\projects\sar"
$o = "$root\sar-env\_eval"
while ($true) {
    $l = Get-Content "$o\q_parN.log" -Tail 6
    if (($l -match 'done bd[34]_').Count -gt 0 -and ($l[-1] -match 'all done')) { break }
    Start-Sleep 30
}
Start-Sleep 20
Remove-Item "$o\q_parN.done" -ErrorAction SilentlyContinue
& "$root\_scratch\parN.ps1" -Jobs "$root\_scratch\jobs40.txt" -MissionS 600
