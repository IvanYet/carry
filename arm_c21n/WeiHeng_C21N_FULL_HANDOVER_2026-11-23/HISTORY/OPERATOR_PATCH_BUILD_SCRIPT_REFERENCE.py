from pathlib import Path
import hashlib, shutil
B=Path('/mnt/data/WeiHeng_C21N_V7_LIFTED_A2_040_2026-11-23')
D=Path('/mnt/data/WeiHeng_C21N_V7_A2_040_OPERATOR_TRIAL_2026-11-23')
(D/'source').mkdir(parents=True,exist_ok=True)
bridge=(B/'source/arm_serial_ros_c20k.py').read_text()
cls=(B/'source/cycle_gate_c21v7.py').read_text()
original_bridge=hashlib.sha256(bridge.encode()).hexdigest()
original_cls=hashlib.sha256(cls.encode()).hexdigest()
bridge=bridge.replace('        from v7_path import validate_audit_receipt\n', '        from v7_path import validate_audit_receipt\n        v7_operator_trial=(os.getenv("C21_V7_OPERATOR_TRIAL", "0")=="1")\n')
old='''                                        # Refuse an old audit from a different bag position or IK plan.
                                        auditfile=Path(__file__).resolve().parent/'c21_v7_attached_audit.json'
                                        if not auditfile.is_file():
                                            raise ValueError('V7 needs offline attached-bag/shield audit: c21_v7_attached_audit.json')
                                        cert=json.loads(auditfile.read_text())
                                        phash=hashlib.sha256(c21_file.read_bytes()).hexdigest()
                                        validate_audit_receipt(cert,plan21['goal'],phash)
                                        proposed=MoveGripCycleV7(plan21,certificate=cert)'''
new='''                                        # Explicit supervised operator-trial override applies ONLY
                                        # to V7's attached-object certificate. Grasp planning,
                                        # all firmware limits, C20C2 known collision combination,
                                        # encoder feedback, and autonomous stop logic remain live.
                                        if v7_operator_trial:
                                            cert=None
                                            proposed=MoveGripCycleV7(plan21,certificate=None,
                                                                    experimental=True)
                                            print('[V7 OPERATOR TRIAL] ATTACHED BAG/SHIELD AUDIT NOT VERIFIED; operator assumes clearance responsibility.',flush=True)
                                        else:
                                            # Default V7: require exact plan-bound clearance proof.
                                            auditfile=Path(__file__).resolve().parent/'c21_v7_attached_audit.json'
                                            if not auditfile.is_file():
                                                raise ValueError('V7 needs offline attached-bag/shield audit: c21_v7_attached_audit.json (or C21_V7_OPERATOR_TRIAL=1 for supervised experimental mode)')
                                            cert=json.loads(auditfile.read_text())
                                            phash=hashlib.sha256(c21_file.read_bytes()).hexdigest()
                                            validate_audit_receipt(cert,plan21['goal'],phash)
                                            proposed=MoveGripCycleV7(plan21,certificate=cert)'''
assert old in bridge
bridge=bridge.replace(old,new)
old='''    def __init__(self,plan,certificate):
        if not isinstance(certificate,dict) or certificate.get('status')!='PASSED':
            raise ValueError('V7: no verified attached-bag/shield audit certificate')'''
new='''    def __init__(self,plan,certificate=None,experimental=False):
        self.v7_experimental=bool(experimental)
        if not self.v7_experimental and (not isinstance(certificate,dict) or certificate.get('status')!='PASSED'):
            raise ValueError('V7: no verified attached-bag/shield audit certificate')'''
assert old in cls
cls=cls.replace(old,new)
# update misleading certified labels in both forms of controller, not operational safety.
cls=cls.replace('V7 start does not match certified post-lift/retracted pose','V7 start does not match planned post-lift/retracted pose')
cls=cls.replace('C21GRIP OK starts certified reverse folding and lowering.','C21GRIP OK starts reverse folding and lowering.')
cls=cls.replace('V7 A%d left certified small-step corridor','V7 A%d left monitored small-step corridor')
(D/'source/arm_serial_ros_c20k.py').write_text(bridge)
(D/'source/cycle_gate_c21v7.py').write_text(cls)
(D/'hashes.json').write_text(__import__('json').dumps({'original':{'arm_serial_ros_c20k.py':original_bridge,'cycle_gate_c21v7.py':original_cls},'target':{n:hashlib.sha256((D/'source'/n).read_bytes()).hexdigest() for n in ('arm_serial_ros_c20k.py','cycle_gate_c21v7.py')}},indent=2)+'\n')
shutil.copy2(B/'test_v7_state_machine.py',D/'test_v7_state_machine.py')
print('Built',D)
