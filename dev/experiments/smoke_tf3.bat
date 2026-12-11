@echo off
cd /d C:\Users\agcoo\projects\sar\_scratch
set "PYTHONUTF8=1"
set "O=C:\Users\agcoo\projects\sar\_scratch\smoke_tf3.txt"
echo %TIME% > "%O%"
python daily.py 12 tf3 tf4 >> "%O%" 2>&1
python trajline.py tf3_S0 2.13 5.91 >> "%O%" 2>&1
python trajline.py tf3_S0 8.94 6.80 >> "%O%" 2>&1
python trajline.py tf3_M0 16.76 -15.87 >> "%O%" 2>&1
python trajline.py tf3_M0 9.11 -26.46 >> "%O%" 2>&1
cd /d C:\Users\agcoo\projects\sar\sar-env\controllers\proposed_solution\dev\eval\runs
echo traceback files: >> "%O%"
findstr /s /m /c:"Traceback" tf3_*.log tf4_*.log proposed_solution_*.log 2>nul | find /c "tf" >> "%O%"
