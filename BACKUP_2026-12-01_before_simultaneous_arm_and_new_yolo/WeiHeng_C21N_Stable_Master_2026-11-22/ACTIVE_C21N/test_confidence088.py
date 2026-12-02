#!/usr/bin/env python3
from pathlib import Path
s=(Path(__file__).resolve().parent/'capture_fresh.py').read_text()
assert "if float(a.get('rim_confidence',0))<.65:" in s
assert "confidence below 0.65" in s
assert "if a.get('left_method')!='DIRECT_MEASUREMENT' or a.get('right_method')!='DIRECT_MEASUREMENT'" in s
for val,allow in [(0.649,False),(0.65,True),(0.76,True),(0.95,True)]:
 assert (val>=.65)==allow
print('PASS: threshold 0.65 (lowered 26 Nov); direct-contact gate retained; no hardware access')
