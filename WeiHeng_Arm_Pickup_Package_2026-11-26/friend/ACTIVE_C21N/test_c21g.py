#!/usr/bin/env python3
import subprocess,sys
from pathlib import Path
p=Path(__file__).parent
for t in ['test_package.py','test_plan_move_grip.py']:
 subprocess.run([sys.executable,str(p/t)],check=True)
print('C21G PACKAGE PASS')
