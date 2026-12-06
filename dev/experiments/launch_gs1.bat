@echo off
cd /d C:\Users\agcoo\projects\sar\_scratch
set "PYTHONUTF8=1"
set "O=C:\Users\agcoo\projects\sar\_scratch\launch_gs1.txt"
echo %TIME% > "%O%"
tasklist | find /c "webots-bin" >> "%O%"
python make_gs1.py ps_rp1.py ps_gs1.py >> "%O%" 2>&1 || goto :eof
python -m py_compile ps_gs1.py >> "%O%" 2>&1 || goto :eof
python -c "W=('medium','small','large');open('jobs49.txt','w').write(''.join(f'gs1 ps_gs1.py {w} {k}\n' for k in range(12) for w in W));open('jobs50.txt','w').write(''.join(f'x6gs1 ps_gs1.py {w} {k}\n' for k in range(12) for w in W))" >> "%O%" 2>&1
powershell -NoProfile -Command "(Get-Content chain_nw1.ps1) -replace 'jobs47','jobs49' -replace 'jobs48','jobs50' | Set-Content chain_gs1.ps1 -Encoding ascii"
start "" /b powershell -NoProfile -ExecutionPolicy Bypass -WindowStyle Hidden -File C:\Users\agcoo\projects\sar\_scratch\chain_gs1.ps1
echo launched %TIME% >> "%O%"
