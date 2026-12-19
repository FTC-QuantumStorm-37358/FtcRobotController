#!/usr/bin/env python3
"""Offline end-to-end collector checks using a fake ADB; never contacts a robot."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

FAKE_ADB = r'''#!/usr/bin/env python3
import sys, os, time
from pathlib import Path
args=sys.argv[1:]
with open(os.environ['ADB_TRACE'],'a') as f: f.write(repr(args)+'\n')
mode=os.environ['FAKE_MODE']
if args==['devices','-l']:
 print('List of devices attached\nemulator-5554 device product:sdk model:sdk')
 if mode!='absent': print('192.168.43.1:5555 device product:control_hub model:Control_Hub')
 sys.exit()
if args[:2]!=['-s','192.168.43.1:5555']: sys.exit(9)
a=args[2:]
if a[:3]==['shell','pm','path']: print('package:/data/app/ftc/base.apk')
elif a[:2]==['shell','date']: print('Sat Dec 5 12:00:00 PST 2026')
elif a[:2]==['shell','getprop']: print('Control Hub')
elif a[:2]==['shell','dumpsys']: print('versionName=12.0')
elif a[0]=='logcat':
 if '-g' in a: print('main: ring buffer is 256 KiB')
 else:
  print('12-05 12:00:00.000 E RobotCore: I2C_TIMEOUT_SDA_STUCK',flush=True)
  if '-d' not in a: time.sleep(30)
elif a[0]=='shell' and a[1].startswith('ls -t'): print('/sdcard/robotControllerLog.txt')
elif a[0]=='shell' and a[1].startswith('if [ -d'): print('PRESENT' if mode=='saved' else 'ABSENT')
elif a[0]=='pull':
 if 'quantumstorm-logs' in a[1]:
  dest=Path(a[2]);(dest/'system').mkdir(parents=True)
  (dest/'qs-session-0000.log').write_text('12-05 11:00:00.000 I ShooterDiag: session=test mode=auto targetRpm=2970 volts=12.8\n')
  (dest/'system/system-session-0000.log').write_text('12-05 11:00:01.000 E RobotCore: odometry_1 FAULT_BAD_READ\n')
 else: Path(a[2]).write_text('robot history\n')
else: sys.exit(8)
'''


class CollectorChecks(unittest.TestCase):
    def test_saved_and_older_builds_without_live_recording(self):
        with tempfile.TemporaryDirectory(prefix='hub-collector-check-') as temp:
            root = Path(temp)
            adb = root / 'adb'
            adb.write_text(FAKE_ADB)
            adb.chmod(0o755)
            trace = root / 'trace'
            for mode in ['saved', 'old', 'absent']:
                with self.subTest(mode=mode):
                    out = root / mode
                    result = subprocess.run(['python3', str(Path(__file__).with_name('collect_control_hub_logs.py')),
                                             '--adb', str(adb), '--output', str(out), '--wait-seconds', '0',
                                             '--live-seconds', '0'], capture_output=True, text=True, timeout=10,
                                            env=dict(os.environ, ADB_TRACE=str(trace), FAKE_MODE=mode))
                    self.assertEqual(result.returncode, 1 if mode == 'absent' else 0, result.stdout + result.stderr)
                    if mode == 'absent':
                        continue
                    self.assertEqual((out/'capture-errors.txt').read_text(), '')
                    self.assertIn('I2C_TIMEOUT', (out/'shooter-and-odometry.log').read_text())
                    self.assertEqual((out/'robot-logs/00-robotControllerLog.txt').read_text(), 'robot history\n')
                    if mode == 'saved':
                        self.assertIn('mode=auto', (out/'shooter-and-odometry.log').read_text())
                        self.assertIn('FAULT_BAD_READ', (out/'shooter-and-odometry.log').read_text())
                        self.assertIn('Saved diagnostic files: 1', (out/'summary.txt').read_text())
                    else:
                        self.assertIn('No ShooterDiag records', (out/'summary.txt').read_text())
            calls = trace.read_text()
            for forbidden in ['kill-server', 'reboot', 'install', 'emulator-5554', "'logcat', '-c'"]:
                self.assertNotIn(forbidden, calls)


if __name__ == '__main__':
    unittest.main()
