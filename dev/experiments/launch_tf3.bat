@echo off
cd /d C:\Users\agcoo\projects\sar\_scratch
set "PYTHONUTF8=1"
set "O=C:\Users\agcoo\projects\sar\_scratch\launch_tf3.txt"
echo %TIME% > "%O%"
tasklist | find "webots-bin" >nul && (echo SIMS ALREADY RUNNING - not launching >> "%O%" & goto :eof)
python fix_tf1.py >> "%O%" 2>&1 || goto :eof
python make_tf1.py ps_rp1.py ps_tf3.py >> "%O%" 2>&1 || goto :eof
python make_tf1.py ps_rp1.py ps_tf4.py --extend >> "%O%" 2>&1 || goto :eof
python -m py_compile ps_tf3.py ps_tf4.py >> "%O%" 2>&1 || goto :eof
python -c "W=('medium','small','large');open('jobs53.txt','w').write(''.join(f'{e} ps_{e}.py {w} {k}\n' for k in range(12) for e in ('tf3','tf4') for w in W));open('jobs54.txt','w').write(''.join(f'x6{e} ps_{e}.py {w} {k}\n' for k in range(12) for e in ('tf3','tf4') for w in W))" >> "%O%" 2>&1
powershell -NoProfile -Command "(Get-Content chain_nw1.ps1) -replace 'jobs47','jobs53' -replace 'jobs48','jobs54' | Set-Content chain_tf3.ps1 -Encoding ascii"
start "" /b powershell -NoProfile -ExecutionPolicy Bypass -WindowStyle Hidden -File C:\Users\agcoo\projects\sar\_scratch\chain_tf3.ps1
echo launched %TIME% >> "%O%"
