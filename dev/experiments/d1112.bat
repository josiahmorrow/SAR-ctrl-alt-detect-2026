@echo off
cd /d C:\Users\agcoo\projects\sar\_scratch
set "PYTHONUTF8=1"
set "O=C:\Users\agcoo\projects\sar\_scratch\d1112.txt"
echo %DATE% %TIME% > "%O%"
tasklist | find /c "webots-bin" >> "%O%"
powershell -NoProfile -Command "Get-Content C:\Users\agcoo\projects\sar\sar-env\_eval\q_parN.log -Tail 2" >> "%O%"
python daily.py 12 rp1 tf3 tf4 >> "%O%" 2>&1
python daily.py 12 x6rp1 x6tf3 x6tf4 >> "%O%" 2>&1
python navfail.py tf3 12 >> "%O%" 2>&1
python navfail.py tf4 12 >> "%O%" 2>&1
python navfail.py x6tf4 12 >> "%O%" 2>&1
echo done >> "%O%"
