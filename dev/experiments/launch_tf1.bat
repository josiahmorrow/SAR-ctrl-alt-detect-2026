@echo off
cd /d C:\Users\agcoo\projects\sar\_scratch
set "PYTHONUTF8=1"
set "O=C:\Users\agcoo\projects\sar\_scratch\launch_tf1.txt"
echo %TIME% > "%O%"
tasklist | find /c "webots-bin" >> "%O%"
tasklist | find "webots-bin" >nul && (echo SIMS ALREADY RUNNING - not launching >> "%O%" & goto :eof)
python make_tf1.py ps_rp1.py ps_tf1.py >> "%O%" 2>&1 || goto :eof
python make_tf1.py ps_rp1.py ps_tf2.py --extend >> "%O%" 2>&1 || goto :eof
python -m py_compile ps_tf1.py ps_tf2.py >> "%O%" 2>&1 || goto :eof
python -c "W=('medium','small','large');open('jobs51.txt','w').write(''.join(f'{e} ps_{e}.py {w} {k}\n' for k in range(12) for e in ('tf1','tf2') for w in W));open('jobs52.txt','w').write(''.join(f'x6{e} ps_{e}.py {w} {k}\n' for k in range(12) for e in ('tf1','tf2') for w in W))" >> "%O%" 2>&1
powershell -NoProfile -Command "(Get-Content chain_nw1.ps1) -replace 'jobs47','jobs51' -replace 'jobs48','jobs52' | Set-Content chain_tf1.ps1 -Encoding ascii"
start "" /b powershell -NoProfile -ExecutionPolicy Bypass -WindowStyle Hidden -File C:\Users\agcoo\projects\sar\_scratch\chain_tf1.ps1
echo launched %TIME% >> "%O%"
