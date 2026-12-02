#!/usr/bin/env python3
"""V7 installer, surgically patches only the serial bridge and adds V7 modules.

Always preserves uploaded working V5 gripper, V6 homing/return and ROS scripts.
Only offline unit tests are performed here; hardware not accessed.
"""
import argparse
import hashlib
import json
import os
import shutil
import subprocess
import sys
from datetime import datetime,timezone
from pathlib import Path
HERE=Path(__file__).resolve().parent
SRC=HERE/'source'
DEFAULT=Path.home()/'Downloads/WeiHeng_C21N_Stable_Master_2026-11-22/ACTIVE_C21N'
ORIGINAL=('cycle_gate_c21.py','cycle_gate_c21g.py','sequential_gate_c20k.py',
          'arm_serial_ros_c20k.py','plan_fresh_moveit.py','fk_core.py','reference_arm_model.urdf')
PATCH=('arm_serial_ros_c20k.py','cycle_gate_c21v7.py','v7_path.py','v7_audit.py')

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()

def bridge_running():
    for p in Path('/proc').iterdir():
        if not p.name.isdigit() or p.name==str(os.getpid()):continue
        try:parts=(p/'cmdline').read_bytes().split(b'\0')
        except (OSError,PermissionError):continue
        if any(a.rsplit(b'/',1)[-1]==b'arm_serial_ros_c20k.py' for a in parts):return True
    return False

def test(target):
    env={**os.environ,'PYTHONPATH':str(target)+os.pathsep+os.environ.get('PYTHONPATH','')}
    subprocess.run([sys.executable,str(HERE/'test_v7_state_machine.py')],check=True,
                   cwd=target,env=env,timeout=50)
    for name in PATCH:
        subprocess.run([sys.executable,'-m','py_compile',str(target/name)],check=True,
                       cwd=target,env=env,timeout=10)
    print('V7 ALL OFFLINE TESTS PASS',flush=True)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--install',action='store_true')
    p.add_argument('--rollback',action='store_true')
    p.add_argument('--target',type=Path,default=DEFAULT)
    opt=p.parse_args()
    if opt.install and opt.rollback:raise SystemExit('choose --install OR --rollback')
    root=opt.target.expanduser().resolve()
    if not root.is_dir():raise SystemExit('ACTIVE_C21N folder not found: '+str(root))
    # Source fingerprints loaded from provided ZIP, no assumptions about earlier chats.
    orig=json.loads((HERE/'original_uploaded_sha256.json').read_text())
    fresh={x:sha(SRC/x) for x in PATCH}
    current={x:(sha(root/x) if (root/x).is_file() else None) for x in set(ORIGINAL)|set(PATCH)}
    base_ok=all(current[x]==orig[x] for x in ORIGINAL if x!='arm_serial_ros_c20k.py')
    preV7=(base_ok and current['arm_serial_ros_c20k.py']==orig['arm_serial_ros_c20k.py']
           and all(current[x] is None for x in PATCH if x!='arm_serial_ros_c20k.py'))
    installed=(base_ok and all(current[x]==fresh[x] for x in PATCH))
    print('C21N V7 EXACT LIFTED HOLD A2 = 0.400 RAD')
    print('TARGET:',root)
    print('SOURCE:', 'UPLOADED V6 MATCH' if preV7 else 'V7 INSTALLED' if installed else 'UNKNOWN/MODIFIED')
    print('V7 requires measured shield + attached bag MoveIt audit; no hardware writes during install.')
    if opt.rollback:
        if bridge_running():raise SystemExit('REFUSED: serial bridge is running')
        candidates=sorted(root.glob('V7_SOURCE_BACKUP_*/manifest.json'))
        if not candidates:raise SystemExit('REFUSED: no V7 backup found')
        backup=candidates[-1].parent
        if not installed:raise SystemExit('REFUSED: current V7 source changed; no blind rollback')
        for x in ORIGINAL:
            if not (backup/x).is_file() or sha(backup/x)!=orig[x]:
                raise SystemExit('REFUSED: backup fingerprint mismatch '+x)
        for x in ORIGINAL:shutil.copy2(backup/x,root/x)
        for x in PATCH:
            if x not in ORIGINAL and (root/x).is_file():(root/x).unlink()
        print('ROLLBACK COMPLETE: uploaded working V6 controller restored')
        return
    if not opt.install:
        print('READ ONLY; add --install once serial bridge stopped and gripper empty.')
        return
    if bridge_running():raise SystemExit('REFUSED: stop existing serial bridge first')
    if installed:
        print('ALREADY INSTALLED; running offline checks')
        test(root);return
    if not preV7:
        raise SystemExit('REFUSED: uploaded working files no longer match current robot directory; no modifications')
    backup=root/('V7_SOURCE_BACKUP_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ'))
    backup.mkdir()
    for x in ORIGINAL:shutil.copy2(root/x,backup/x)
    (backup/'manifest.json').write_text(json.dumps({'original_sha256':orig,'patched_sha256':fresh},indent=2)+'\n')
    try:
        for x in PATCH:shutil.copy2(SRC/x,root/x)
        test(root)
    except Exception:
        for x in ORIGINAL:shutil.copy2(backup/x,root/x)
        for x in PATCH:
            if x not in ORIGINAL and (root/x).is_file():(root/x).unlink()
        print('ERROR: V7 install failed, original V6 restored',file=sys.stderr)
        raise
    print('V7 SOURCE INSTALLED. C21_POSTLIFT_MODE=V7 is default (audit receipt required).')
    print('Backup folder:',backup)
    print('To use previous known V6 mode: C21_POSTLIFT_MODE=V6 ./RUN_CYCLE.sh')

if __name__=='__main__':main()
