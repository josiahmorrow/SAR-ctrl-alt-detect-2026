@echo off
cd /d C:\Users\agcoo\projects\sar\sar-env\controllers\proposed_solution
set "PYTHONUTF8=1"
set "PY=C:\Users\agcoo\projects\sar\sar-env\.venv\Scripts\python.exe"
set "N=C:\Users\agcoo\projects\sar\_scratch\whatsthere.py"
set "O=C:\Users\agcoo\projects\sar\_scratch\whatsthere.txt"
"%PY%" -X utf8 "%N%" small -0.4 3.4 > "%O%" 2>&1
"%PY%" -X utf8 "%N%" large 15.2 -3.0 >> "%O%" 2>&1
"%PY%" -X utf8 "%N%" medium 14.3 -21.0 >> "%O%" 2>&1
"%PY%" -X utf8 "%N%" medium 15.8 -17.3 >> "%O%" 2>&1
"%PY%" -X utf8 "%N%" medium 10.2 -14.8 >> "%O%" 2>&1
type "%O%"
