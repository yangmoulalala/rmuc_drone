#!/usr/bin/env python3
"""Protected bench checks: TERM/STOP recovery and preview return to one runtime."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import urllib.error
import urllib.request

import paramiko


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--port',type=int,default=8767)
    args=ap.parse_args();args.out.mkdir(parents=True,exist_ok=False)
    root=Path(__file__).resolve().parents[1]
    expected_id=json.loads((root/'cfg/current-policy.json').read_text())['policy_id']
    c=paramiko.SSHClient();c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect('172.32.0.93',username='root',password=os.environ.get('DRONE_SSH_PASSWORD','luckfox'),
              timeout=8,allow_agent=False,look_for_keys=False)

    def remote(command):
        _,o,e=c.exec_command(command,timeout=20);text=o.read().decode();error=e.read().decode()
        if o.channel.recv_exit_status():raise RuntimeError(error or text)
        return text

    def status():
        text=remote('cat /tmp/drone-policy.status 2>/dev/null || true')
        return dict(line.split('=',1) for line in text.splitlines() if '=' in line)

    def protected(s):
        return (s.get('armed')=='0' and s.get('override_active')=='0' and
                s.get('fc_failsafe')=='1' and s.get('camera_calibrated')=='0' and
                s.get('policy_id')==expected_id and s.get('camera_tilt_deg')=='14.0' and
                s.get('mass_kg')=='0.110' and s.get('policy_valid')=='1')

    def wait_new(old_pid):
        deadline=time.monotonic()+30
        while time.monotonic()<deadline:
            s=status()
            if s.get('pid') and s['pid']!=old_pid and int(s.get('frame','0'))>=150:
                if not protected(s):raise RuntimeError(f'Unexpected control state: {s}')
                return s
            time.sleep(.5)
        raise RuntimeError('Service did not recover')

    preview=None
    try:
        first=status()
        if not protected(first):raise RuntimeError('Requires disarmed, FAILSAFE, Override off and uncalibrated camera bench')
        report={'before':first}
        for signal in ('TERM','STOP'):
            current=status();remote(f'kill -{signal} {int(current["pid"])}')
            report[f'after_{signal.lower()}']=wait_new(current['pid'])
            print(f'{signal} recovery PASS',flush=True)
        with (args.out/'preview.log').open('w') as log:
            preview=subprocess.Popen([sys.executable,str(root/'tools/live_preview.py'),'--port',str(args.port),
                                      '--every','4'],stdout=log,stderr=subprocess.STDOUT,cwd=root)
            deadline=time.monotonic()+25
            while True:
                try:
                    with urllib.request.urlopen(f'http://127.0.0.1:{args.port}/frame.json',timeout=2) as r:
                        metadata=json.load(r)
                    with urllib.request.urlopen(f'http://127.0.0.1:{args.port}/raw.nv12',timeout=3) as r:
                        frame=r.read()
                    break
                except (urllib.error.URLError,TimeoutError):
                    if preview.poll() is not None or time.monotonic()>deadline:raise
                    time.sleep(.5)
            assert (metadata['width'],metadata['height'])==(640,480)
            assert len(frame)==640*480*3//2
            report['preview']={'metadata':metadata,'nv12_bytes':len(frame)}
            report['preview']['supervisor_stopped']=not remote('pidof policy_supervisor.sh || true').strip()
            preview.terminate();preview.wait(timeout=20);preview=None
        report['after_preview']=wait_new(report['after_stop']['pid'])
        processes=remote('pidof drone_shadow').split()
        assert len(processes)==1 and processes[0]==report['after_preview']['pid']
        report['single_runtime']=True
        report['limits']='Protected bench only; no transmitter switching, battery flight, ARM or motor commands.'
        (args.out/'results.json').write_text(json.dumps(report,indent=2)+'\n')
        print('Preview 640x480 and return to single guarded runtime PASS')
    finally:
        if preview is not None:
            preview.terminate();preview.wait(timeout=20)
        c.close()


if __name__=='__main__':main()
