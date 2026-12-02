# Wei Heng C21N — FULL HANDOVER, latest V7 A2=0.400, 23 Nov 2026

**Start here.** This archive is a **portable code-and-memory handover**, *not* a one-click live robot installer.

## File navigation

1. **`PROJECT_MEMORY_LATEST_2026-11-23.md`** — master ChatGPT memory, exact intended V7 behavior, C21N history, physical outcomes vs offline tests, Ubuntu commands, safety/error conditions. **Upload this file in a new ChatGPT chat** and instruct the assistant to read it fully before changing code.
2. `SOURCE_HISTORY_2026-11-23.md` — chronological source lineage and notable logs from the Arm ROS2 Integration Plan and its branches.
3. **`SOURCE_FULL_ACTIVE_REFERENCE/`** — comprehensive runnable-looking Python tree reconstructed from Nov22 stable master + user-uploaded V6 7 files + V7 full patch + V7 operator patch. **Do not replace the real ACTIVE_C21N without source diff, version check, and backup.** The reconstructed source passes offline tests, not physical clearance tests.
4. `HISTORY/SOURCE_ZIPS/` — untouched original full baseline, user's actual seven-file controller ZIP, both V7 patch ZIPs, plus historical C20K/workspace ZIPs. These are intact for rollback and provenance.
5. `HISTORY/POSTED_LOGS/` and `HISTORY/NOV22_BASELINE_DOCS/` — source snippets, logs, baseline project handover docs, earlier success evidence.
6. `TESTS/` — latest V7 offline tests. `SOURCE_FULL_ACTIVE_REFERENCE/test_package.py` — older C21N regression suite.
7. `INTEGRITY_SHA256.json` — cryptographic hash manifest for all files (except itself, metadata, generated caches).
8. `verify_handover.py` — safe (no ROS/serial/motors) integrity + source-lineage + simulation checks.
9. `CAPTURE_LIVE_MACHINE_SOURCES.sh` — optional user-side read-only source capture to fill gaps in external Orbbec, ROS and active laptop folders.

## Latest requested V7 posture — remember these numbers

```
A0  +1.060000 rad   (base)
A1  +0.200000 rad
A2  +0.400000 rad   <=== LIFTED HOLD, NOT NORMAL READY
A3  -1.500000 rad
A4  -0.200000 rad
GRIPPER 0.005000 m  (closed)
```

Normal READY is `[1.060,-0.350,0.900,-1.500,-0.200,0.040]`. Preserve C21N's +13mm forward, camera-left +15mm, A4-before-descent, anchored V5 gripper `P` targets, and V6 return fix.

## Latest patch installation state is UNKNOWN

User previously saw certificate gate reject `C21START` and the unmeasured audit geometry reject `v7_audit.py`. The latest issued 2-file `OPERATOR_TRIAL` patch was **not followed by a user-supplied successful install log**. It may or may not exist on the laptop. To avoid overwriting working code, **first read the on-laptop hashes** (from user's `ACTIVE_C21N`) before installing anything.

The operator trial patch, if correctly installed, uses:

```
C21_POSTLIFT_MODE=V7 C21_V7_OPERATOR_TRIAL=1 ./RUN_CYCLE.sh
```

This opt-in skips a V7-specific attached-bag/shield certificate, but is **not** an attached-bag clearance certification. It keeps other firm/guard/watchdog checks, and it was not physically validated in this conversation. Never leave a new loaded robotic motion unattended; account for the real front shield and physical E-stop.

## Validation of this handover (no physical arm)

```bash
cd WeiHeng_C21N_FULL_HANDOVER_2026-11-23
python3 verify_handover.py
```

Expected: all hashes / source lineage verified, V7 state-machine tests and C21N baseline regression suite PASS. This does not connect ROS/serial or move motors.

## What to tell the next ChatGPT conversation

> Read `PROJECT_MEMORY_LATEST_2026-11-23.md` and `SOURCE_HISTORY_2026-11-23.md` entirely. Inspect the files in `SOURCE_FULL_ACTIVE_REFERENCE/` and the exact prior source ZIPs before proposing edits. I want a Wei Heng C21N autonomous V7 bag pickup with lifted hold A0=1.06 A1=+0.20 A2=+0.40 A3=-1.50 A4=-0.20 closed gripper .005. Preserve the working C21N +13mm/+15mm wrist-first pickup, V5 anchored gripper, V6 auto lift and A0 release/READY fix. Cross-check current laptop hashes/J feedback; explicitly separate offline pass from physical trial results. Do not reintroduce V6 lift-only posture when I ask for V7.
