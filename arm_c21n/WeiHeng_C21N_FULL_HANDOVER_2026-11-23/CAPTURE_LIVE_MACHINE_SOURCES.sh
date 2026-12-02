#!/usr/bin/env bash
# OPTIONAL: read-only source-code snapshot of on-laptop sources not available in ChatGPT ZIP.
# Never opens serial, never uses ROS, never drives motors. You should review the resulting ZIP before sharing.
set -euo pipefail
python3 - <<'PY'
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED
from datetime import datetime
import os

home=Path.home()
roots=[
    home/'Downloads/WeiHeng_C21N_Stable_Master_2026-11-22/ACTIVE_C21N',
    home/'Downloads/arm_bag_grasp_v23',
    home/'arm_orbbec_integration',
    home/'arm_camera_vision_standalone',
    home/'orbbec_ws/src',
    home/'arm_step37_offline_ws/src',
]
allowed={'.py','.sh','.ino','.cpp','.c','.h','.hpp','.yaml','.yml','.xml','.launch','.xacro',
         '.urdf','.srdf','.rviz','.md','.txt','.json','.cfg','.toml','.cmake','.cpp','.hpp'}
exclude_dirs={'.git','.venv','venv','node_modules','build','install','log','logs','__pycache__',
              '.cache','data','datasets','bags','recordings','tmp'}
exclude_words=('password','secret','credential','private_key','token','oauth','client_secret','aws',
               'id_rsa','apikey','api_key','keyring')
out=home/'Downloads'/('WeiHeng_LIVE_MACHINE_SOURCE_SNAPSHOT_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'.zip')
count=0;skipped=0
with ZipFile(out,'w',compression=ZIP_DEFLATED,compresslevel=6) as z:
    for root in roots:
        if not root.is_dir():print('MISSING external root:',root);continue
        for current, dirs, files in os.walk(root, followlinks=False):
            dirs[:]=[d for d in dirs if d not in exclude_dirs and not (Path(current)/d).is_symlink()]
            for n in files:
                p=Path(current)/n
                if p.is_symlink() or p.suffix.lower() not in allowed or n.startswith('.') or any(w in n.lower() for w in exclude_words):
                    skipped+=1;continue
                try:
                    if p.stat().st_size>8*1024*1024:skipped+=1;continue
                    z.write(p,arcname=('%s/%s'%(root.name,p.relative_to(root))).replace('..','_'))
                    count+=1
                except (OSError,PermissionError):skipped+=1
    z.writestr('SOURCE_SNAPSHOT_NOTE.txt','Read-only code snapshot. Review every file before uploading; user is responsible for removing credentials. This is NOT a current runtime/physical-state capture.\n')
print('ARCHIVE:',out)
print('FILES:',count,'SKIPPED:',skipped)
print('REVIEW the source contents for secrets before sharing!')
PY
