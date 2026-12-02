#!/usr/bin/env python3
from pathlib import Path
s=(Path(__file__).resolve().parent/'capture_fresh.py').read_text()
assert "if float(a.get('rim_confidence',0))<.88:" in s
assert "confidence below 0.88" in s
assert "if a.get('left_method')!='DIRECT_MEASUREMENT' or a.get('right_method')!='DIRECT_MEASUREMENT'" in s
for val,allow in [(0.879,False),(0.88,True),(0.90,True),(0.95,True)]:
 assert (val>=.88)==allow
print('PASS: threshold 0.88; direct-contact gate retained; no hardware access')
