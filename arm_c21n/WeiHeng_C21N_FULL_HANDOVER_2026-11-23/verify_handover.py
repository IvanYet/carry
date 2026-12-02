#!/usr/bin/env python3
"""Verify the handover ZIP contents and run PURE SOFTWARE tests. NO ROS/serial/motor calls."""
from pathlib import Path
import hashlib,json,os,subprocess,sys

ROOT=Path(__file__).resolve().parent
SRC=ROOT/'SOURCE_FULL_ACTIVE_REFERENCE'

def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()

def main():
    manifest=json.loads((ROOT/'INTEGRITY_SHA256.json').read_text())
    expected=manifest['sha256_files']
    wrong=[]
    for rel,wanted in expected.items():
        p=ROOT/rel
        if not p.is_file():wrong.append('MISSING '+rel)
        elif sha(p)!=wanted:wrong.append('MISMATCH '+rel)
    if wrong:
        for x in wrong:print('FAIL',x)
        raise SystemExit('FAIL: sha256 verification')
    print('PASS: SHA256 integrity for',len(expected),'files')
    original=json.loads((ROOT/'HISTORY/PATCH_INSTALLER_FULL_V7/original_uploaded_sha256.json').read_text())
    import zipfile
    with zipfile.ZipFile(ROOT/'HISTORY/SOURCE_ZIPS/WeiHeng_CURRENT_CONTROLLER_FOR_V7.zip') as z:
        for n,hashval in original.items():
            assert hashlib.sha256(z.read(n)).hexdigest()==hashval, 'Uploaded original file mismatch: '+n
    operator=json.loads((ROOT/'HISTORY/PATCH_INSTALLER_OPERATOR_TRIAL/hashes.json').read_text())
    for n,want in operator['target'].items():
        assert sha(SRC/n)==want, 'Merged operator patch hash mismatch: '+n
    print('PASS: uploaded V6 working-source hashes + final operator patch hashes')
    assert (SRC/'v7_path.py').is_file()
    sys.path.insert(0,str(SRC))
    from v7_path import TARGET, GRIP
    assert TARGET==(1.06,.2,.4,-1.5,-.2) and GRIP==.005
    print('PASS: exact V7 LIFTED posture A2=0.400, closed gripper 0.005')
    env=os.environ.copy();env['PYTHONPATH']=str(SRC)+os.pathsep+env.get('PYTHONPATH','')
    for script in (ROOT/'TESTS/test_operator_trial.py',ROOT/'TESTS/test_v7_state_machine.py',SRC/'test_package.py'):
        print('\nRUN SOFTWARE-ONLY TEST:',script.name,flush=True)
        subprocess.run([sys.executable,str(script)],cwd=SRC,env=env,check=True,timeout=60)
    print('\nALL HANDOVER INTEGRITY + OFFLINE TESTS PASS')
    print('NO SERIAL PORT, NO ROS, NO MOTOR ACCESS; physical V7 trial NOT certified')
if __name__=='__main__':main()
