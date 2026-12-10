@echo off
cd /d C:\Users\agcoo\projects\sar\_scratch
set "PYTHONUTF8=1"
set "O=C:\Users\agcoo\projects\sar\_scratch\d1012.txt"
echo %DATE% %TIME% > "%O%"
tasklist | find /c "webots-bin" >> "%O%"
powershell -NoProfile -Command "Get-Content C:\Users\agcoo\projects\sar\sar-env\_eval\q_parN.log -Tail 2" >> "%O%"
python daily.py 12 rp1 tf1 tf2 >> "%O%" 2>&1
python daily.py 12 x6rp1 x6tf1 x6tf2 >> "%O%" 2>&1
python navfail.py rp1 12 >> "%O%" 2>&1
python navfail.py tf1 12 >> "%O%" 2>&1
python navfail.py tf2 12 >> "%O%" 2>&1
python navstate.py tf1 >> "%O%" 2>&1
echo done >> "%O%"
