#!/usr/bin/env python3
"""Surgically updates two V7 files; strict hashes, backup, offline regression."""
from pathlib import Path
import argparse,hashlib,json,os,shutil,subprocess,sys
ROOT=Path(__file__).resolve().parent
DEFAULT=Path.home()/'Downloads/WeiHeng_C21N_Stable_Master_2026-11-22/ACTIVE_C21N'
FILES=('arm_serial_ros_c20k.py','cycle_gate_c21v7.py')
HASHES=json.loads((ROOT/'hashes.json').read_text())
def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def running():
    for p in Path('/proc').iterdir():
        if not p.name.isdigit() or p.name==str(os.getpid()):continue
        try:parts=(p/'cmdline').read_bytes().split(b'\0')
        except OSError:continue
        if any(a.rsplit(b'/',1)[-1]==b'arm_serial_ros_c20k.py' for a in parts):return True
    return False
def main():
    ap=argparse.ArgumentParser();ap.add_argument('--target',type=Path,default=DEFAULT)
    g=ap.add_mutually_exclusive_group();g.add_argument('--install',action='store_true');g.add_argument('--rollback',action='store_true')
    opt=ap.parse_args();dest=opt.target.expanduser().resolve()
    if not dest.is_dir():raise SystemExit('ACTIVE_C21N directory not found: '+str(dest))
    hashes={n:digest(dest/n) if (dest/n).is_file() else None for n in FILES}
    state=('ORIGINAL V7' if all(hashes[n]==HASHES['original'][n] for n in FILES) else
           'OPERATOR PATCH' if all(hashes[n]==HASHES['target'][n] for n in FILES) else 'UNKNOWN/MODIFIED')
    print('CURRENT:',state,'DIRECTORY:',dest,flush=True)
    if not (opt.install or opt.rollback):
        print('READ ONLY: add --install or --rollback');return
    if running():raise SystemExit('STOP THE EXISTING SERIAL BRIDGE BEFORE INSTALL/ROLLBACK')
    backup=dest/'V7_A2_040_OPERATOR_TRIAL_BACKUP'
    if opt.rollback:
        if state!='OPERATOR PATCH':raise SystemExit('REFUSED rollback: not patched source')
        if not all((backup/n).is_file() and digest(backup/n)==HASHES['original'][n] for n in FILES):
            raise SystemExit('REFUSED rollback: exact original V7 backup absent')
        for n in FILES:shutil.copy2(backup/n,dest/n)
        print('ORIGINAL V7 RESTORED');return
    if state=='UNKNOWN/MODIFIED':raise SystemExit('REFUSED: existing source differs from uploaded V7; no changes')
    if state=='OPERATOR PATCH':
        print('ALREADY PATCHED');return
    if backup.exists() and not all((backup/n).is_file() and digest(backup/n)==HASHES['original'][n] for n in FILES):
        raise SystemExit('REFUSED: existing backup unexpected')
    backup.mkdir(exist_ok=True)
    for n in FILES:shutil.copy2(dest/n,backup/n)
    try:
        for n in FILES:shutil.copy2(ROOT/'source'/n,dest/n)
        for n in FILES:
            if digest(dest/n)!=HASHES['target'][n]:raise AssertionError('patch hash mismatch: '+n)
        env=dict(os.environ,PYTHONPATH=str(dest)+os.pathsep+os.getenv('PYTHONPATH',''))
        for test in ('test_operator_trial.py','test_v7_state_machine.py'):
            subprocess.run([sys.executable,str(ROOT/test)],env=env,cwd=dest,check=True,timeout=45)
        for n in FILES:subprocess.run([sys.executable,'-m','py_compile',str(dest/n)],check=True)
    except Exception:
        for n in FILES:shutil.copy2(backup/n,dest/n)
        print('PATCH FAILED; ORIGINAL V7 RESTORED',file=sys.stderr)
        raise
    print('V7 OPERATOR TRIAL PATCH INSTALLED: A2=0.400; DEFAULT CERTIFICATE MODE STILL ACTIVE')
    print('Use C21_POSTLIFT_MODE=V7 C21_V7_OPERATOR_TRIAL=1 ./RUN_CYCLE.sh for supervised experimental movement.')
if __name__=='__main__':main()
