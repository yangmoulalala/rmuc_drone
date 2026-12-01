"""Run the actual supervisor against a stalled camera and an independent control clock."""
from pathlib import Path
import os
import subprocess
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]

def main():
    parent = ROOT / 'onboard/build'
    parent.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='supervisor-test-', dir=parent) as folder:
        base = Path(folder)
        def executable(name, text):
            p = base / name
            p.write_text(text)
            p.chmod(0o755)
        (base/'camera_config.sh').write_text('CAMERA_DEVICE=/dev/null\n')
        executable('prepare_camera.sh', '#!/bin/sh\nexit 0\n')
        executable('sleep', '#!/bin/sh\n/bin/sleep 0.03\n')
        executable('drone_shadow', r'''#!/usr/bin/env python3
from pathlib import Path
import os,sys,time
base=Path(__file__).resolve().parent
path=Path(sys.argv[sys.argv.index('--status')+1])
with (base/'starts').open('a') as f:f.write(str(os.getpid())+'\n')
ticks=1
while True:
    if not (base/'freeze').exists():ticks+=1
    p=path.with_suffix('.new')
    p.write_text('frame=1\ncontrol_ticks=%d\n'%ticks)
    p.replace(path)
    time.sleep(.004)
''')
        source=(ROOT/'onboard/policy_supervisor.sh').read_text()
        source=source.replace('BASE=/oem/drone','BASE='+str(base))
        source=source.replace('/run/drone-',str(base/'run-drone-'))
        source=source.replace('/tmp/drone-',str(base/'tmp-drone-'))
        source=source.replace('[ ! -e /dev/ttyS4 ]','[ ! -e /dev/null ]')
        executable('supervisor.sh',source)
        env=os.environ.copy();env['PATH']=str(base)+':'+env['PATH']
        with (base/'output').open('w') as out:
            process=subprocess.Popen([str(base/'supervisor.sh')],stdout=out,stderr=out,env=env)
            try:
                start=time.monotonic()
                while not (base/'starts').exists():
                    assert process.poll() is None and time.monotonic()-start<3
                    time.sleep(.01)
                time.sleep(.45) # More than ten virtual seconds, constant frame=1.
                starts=(base/'starts').read_text().splitlines()
                assert len(starts)==1, (starts,(base/'output').read_text())
                (base/'freeze').touch()
                start=time.monotonic()
                while len((base/'starts').read_text().splitlines())<2:
                    assert process.poll() is None and time.monotonic()-start<3
                    time.sleep(.01)
                assert 'status heartbeat expired' in (base/'output').read_text()
            finally:
                process.terminate();process.wait(timeout=3)
    print('Supervisor PASS: frozen image with progressing control remains alive; frozen control restarts; actual shell runs in isolated fixtures')

if __name__=='__main__':main()
