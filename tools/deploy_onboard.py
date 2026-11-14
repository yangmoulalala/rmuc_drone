#!/usr/bin/env python3
"""Install a built runtime on a disarmed bench, preserving a board rollback.

Does not modify FC settings, camera drivers or calibration. Requires an existing
guarded service, and checks the disarmed FC via an exclusive read-only MSP probe.
"""
import argparse
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import shlex
import time
from zoneinfo import ZoneInfo

import paramiko


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--host', default='172.32.0.93')
    ap.add_argument('--out', type=Path)
    args = ap.parse_args()
    root = Path(__file__).resolve().parents[1]
    active = json.loads((root/'cfg/current-policy.json').read_text())
    local = {name: root/'onboard/build/arm'/name for name in ('drone_shadow', 'fc_setup')}
    for path in local.values():
        if not path.is_file():
            raise RuntimeError(f'Build first: make -C onboard arm ({path})')
    stamp = datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d-%H%M%S')
    release = f'/root/drone-camera-releases/current-policy-{stamp}'
    args.out = args.out or root/Path(active['evaluation']).parent/f'deployment-{stamp}'
    args.out.mkdir(parents=True, exist_ok=False)
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(args.host, username='root', password=os.environ.get('DRONE_SSH_PASSWORD', 'luckfox'),
                   timeout=8, allow_agent=False, look_for_keys=False)

    def run(command):
        _, out, err = client.exec_command(command, timeout=35)
        text, error = out.read().decode(), err.read().decode()
        if out.channel.recv_exit_status():
            raise RuntimeError(f'{command}\n{text}\n{error}')
        return text

    def status():
        return dict(line.split('=', 1) for line in run('cat /tmp/drone-policy.status').splitlines() if '=' in line)

    installed = False
    stopped = False
    was_running = False
    try:
        owners = run('pidof drone_shadow || true').split()
        was_running = bool(run('pidof policy_supervisor.sh || true').strip())
        before = status() if owners else {'service': 'stopped', 'status_file': 'stale; not used for ARM check'}
        if owners and (not was_running or before.get('mode') != 'policy' or owners != [before.get('pid')]):
            raise RuntimeError('Close preview/other camera owner before deploying')
        # This tool is for bench deployment; never interrupt an active takeover.
        if owners and (before.get('armed') != '0' or before.get('override_active') != '0'
                       or before.get('control_state') == 'policy_active'):
            raise RuntimeError('Refusing deployment during takeover; return to manual bench state first')
        (args.out/'status-before.json').write_text(json.dumps(before, indent=2)+'\n')
        run(f'mkdir -p {release}/previous {release}/stage')
        run(f'cp /oem/drone/drone_shadow /oem/drone/fc_setup {release}/previous/')
        (args.out/'board-hashes-before.txt').write_text(run(
            'sha256sum /oem/drone/drone_shadow /oem/drone/fc_setup /oem/drone/camera_model_raw10_640x480'))
        sftp = client.open_sftp()
        try:
            for name, path in local.items():
                target = f'{release}/stage/{name}'
                sftp.put(str(path), target)
                sftp.chmod(target, 0o755)
                if run(f'sha256sum {target}').split()[0] != digest(path):
                    raise RuntimeError(f'Upload hash mismatch: {name}')
            rollback = f'''#!/bin/sh
set -eu
/oem/drone/stop_policy.sh
cp {release}/previous/drone_shadow /oem/drone/drone_shadow.new
chmod 755 /oem/drone/drone_shadow.new
mv /oem/drone/drone_shadow.new /oem/drone/drone_shadow
cp {release}/previous/fc_setup /oem/drone/fc_setup.new
chmod 755 /oem/drone/fc_setup.new
mv /oem/drone/fc_setup.new /oem/drone/fc_setup
sync
'''+('/oem/drone/start_policy.sh\n' if was_running else '')
            with sftp.file(f'{release}/rollback.sh', 'w') as f:
                f.write(rollback)
            sftp.chmod(f'{release}/rollback.sh', 0o755)
        finally:
            sftp.close()
        run('/oem/drone/stop_policy.sh')
        stopped = True
        probe = run(f'{release}/stage/fc_setup --read-adaptation')
        (args.out/'fc-readback.txt').write_text(probe)
        if 'armed=0 ' not in probe or 'override=0 ' not in probe:
            raise RuntimeError('FC probe did not confirm disarmed and Override off')
        for key in ('rc_tuning', 'rc_deadband', 'rate_dynamics', 'analog'):
            if f'{key}=unavailable' in probe or f'{key}=' not in probe:
                raise RuntimeError(f'FC profile is unavailable: {key}')
        installed = True  # Partial replacement must also trigger rollback.
        for name in local:
            run(f'cp {release}/stage/{name} /oem/drone/{name}.new && '
                f'chmod 755 /oem/drone/{name}.new && mv /oem/drone/{name}.new /oem/drone/{name}')
            if run(f'sha256sum /oem/drone/{name}').split()[0] != digest(local[name]):
                raise RuntimeError(f'Installed hash mismatch: {name}')
        run('sync && /oem/drone/start_policy.sh')
        stopped = False
        deadline = time.monotonic()+20
        while True:
            after = status()
            if (after.get('policy_id') == active['policy_id'] and int(after.get('frame', '0')) >= 150
                    and run('pidof drone_shadow || true').split() == [after.get('pid')]
                    and after.get('mapping_state') != 'rc_profile_stale'):
                break
            if time.monotonic() > deadline:
                raise RuntimeError('New runtime did not become ready')
            time.sleep(0.5)
        if (after.get('armed') != '0' or after.get('control_state') == 'policy_active' or after.get('policy_valid') != '1'
                or after.get('override_active') != '0' or after.get('camera_tilt_deg') != '14.0'
                or after.get('mass_kg') != '0.110' or after.get('camera_model_loaded') != '1'
                or after.get('camera_model_stage') != 'bench' or after.get('camera_calibrated') != '0'):
            raise RuntimeError('Unexpected runtime state during protected bench install')
        (args.out/'policy-log.jsonl').write_text(run('cat /tmp/drone-policy.log'))
        if not was_running:
            run('/oem/drone/stop_policy.sh')
        report = {'installed_at': datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(),
                  'release': release, 'rollback_command': f'python3 tools/board_ssh.py {release}/rollback.sh',
                  'sha256': {n: digest(p) for n, p in local.items()}, 'status': after,
                  'service_restored': 'running' if was_running else 'stopped',
                  'scope': 'guarded bench deployment; no FC/camera configuration or flight verification'}
        (args.out/'deployment.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2))
    except BaseException:
        if installed:
            run(f'{shlex.quote(release)}/rollback.sh')
        elif stopped and was_running:
            run('/oem/drone/start_policy.sh')
        raise
    finally:
        client.close()


if __name__ == '__main__':
    main()
