@echo off
cd /d C:\Users\agcoo\projects\sar\_scratch
set "PYTHONUTF8=1"
set "O=C:\Users\agcoo\projects\sar\_scratch\smoke_tf1.txt"
echo %TIME% > "%O%"
tasklist | find /c "webots-bin" >> "%O%"
python daily.py 12 tf1 tf2 >> "%O%" 2>&1
cd /d C:\Users\agcoo\projects\sar\sar-env\controllers\proposed_solution\dev\eval\runs
findstr /s /c:"tf1 known route" /c:"tf1 frontier route" /c:"Traceback" proposed_solution_*.log > "%O%.raw" 2>nul
echo known: >> "%O%"
find /c "tf1 known route" "%O%.raw" >> "%O%"
echo frontier: >> "%O%"
find /c "tf1 frontier route" "%O%.raw" >> "%O%"
echo traceback: >> "%O%"
find /c "Traceback" "%O%.raw" >> "%O%"
powershell -NoProfile -Command "Get-Content '%O%.raw' -TotalCount 8 | ForEach-Object { $_.Substring([Math]::Max(0,$_.Length-110)) }" >> "%O%"
