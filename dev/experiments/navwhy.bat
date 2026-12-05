@echo off
cd /d C:\Users\agcoo\projects\sar\sar-env\controllers\proposed_solution
set "PYTHONUTF8=1"
set "PY=C:\Users\agcoo\projects\sar\sar-env\.venv\Scripts\python.exe"
set "N=C:\Users\agcoo\projects\sar\_scratch\navwhy.py"
set "O=C:\Users\agcoo\projects\sar\_scratch\navwhy_%1.txt"
"%PY%" -X utf8 "%N%" %1 small 2.13 5.91 > "%O%" 2>&1
"%PY%" -X utf8 "%N%" %1 small 8.94 6.80 >> "%O%" 2>&1
"%PY%" -X utf8 "%N%" %1 medium 9.11 -26.46 >> "%O%" 2>&1
"%PY%" -X utf8 "%N%" %1 medium 16.76 -15.87 >> "%O%" 2>&1
"%PY%" -X utf8 "%N%" %1 large 15.74 -6.98 >> "%O%" 2>&1
"%PY%" -X utf8 "%N%" %1 large 8.82 2.42 >> "%O%" 2>&1
echo done
