#!/usr/bin/env python3
"""Fast, direct onboard deployment with automatic binary backup and rollback."""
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


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--host', default='172.32.0.93')
    ap.add_argument('--out', type=Path)
    ap.add_argument('--mission', action='store_true',
                    help='Enable --mission mode via /oem/drone/mission_mode')
    ap.add_argument('--no-mission', action='store_true',
                    help='Disable --mission mode (remove /oem/drone/mission_mode)')
    ap.add_argument('--mission-speed', type=float, default=None,
                    help='Optional approach/ram speed (1.0..2.0 m/s) written to mission_mode')
    ap.add_argument('--mission-low-battery', type=float, default=None,
                    help='Optional low-battery volts (2.8..4.2 V) written to mission_mode')
    ap.add_argument('--approve-camera-policy', action='store_true',
                    help='Deprecated compatibility flag (approval file no longer required)')
    args = ap.parse_args()

    root = Path(__file__).resolve().parents[1]
    local = {name: root / 'onboard/build/arm' / name for name in
             ('drone_shadow', 'fc_setup', 'viewer_stream', 'flight_recorder_worker')}
    local['camera_config.sh'] = root / 'onboard/camera_config.sh'
    local['policy_supervisor.sh'] = root / 'onboard/policy_supervisor.sh'
    for path in local.values():
        if not path.is_file():
            raise RuntimeError(f'Build first: make -C onboard arm ({path})')

    stamp = datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d-%H%M%S')
    release = f'/root/drone-camera-releases/deploy-{stamp}'
    args.out = args.out or root / 'work' / f'deploy-{stamp}'
    args.out.mkdir(parents=True, exist_ok=True)

    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(args.host, username='root',
                   password=os.environ.get('DRONE_SSH_PASSWORD', 'luckfox'),
                   timeout=8, allow_agent=False, look_for_keys=False)

    def run(command: str) -> str:
        _, out, err = client.exec_command(command, timeout=35)
        text, error = out.read().decode(), err.read().decode()
        if out.channel.recv_exit_status():
            raise RuntimeError(f'{command}\n{text}\n{error}')
        return text

    def status() -> dict:
        raw = run('cat /tmp/drone-policy.status 2>/dev/null || true')
        return dict(line.split('=', 1) for line in raw.splitlines() if '=' in line)

    installed = False
    stopped = False
    try:
        before = status()
        (args.out / 'status-before.json').write_text(json.dumps(before, indent=2) + '\n')
        run(f'mkdir -p {release}/previous {release}/stage')
        prior_files = {}
        for name in local:
            prior_files[name] = bool(run(f'test ! -e /oem/drone/{name} || echo present').strip())
            if prior_files[name]:
                run(f'cp /oem/drone/{name} {release}/previous/')

        sftp = client.open_sftp()
        try:
            for name in ('drone-policy.log', 'drone-policy.stderr',
                         'drone-supervisor.log', 'drone-hold.jsonl'):
                try:
                    sftp.get('/tmp/' + name, str(args.out / ('before-' + name)))
                except FileNotFoundError:
                    pass
            for name in ('drone-flight.jsonl', 'drone-flight.jsonl.1'):
                try:
                    sftp.get('/userdata/' + name, str(args.out / ('before-' + name)))
                except FileNotFoundError:
                    pass
            for name, path in local.items():
                target = f'{release}/stage/{name}'
                sftp.put(str(path), target)
                sftp.chmod(target, 0o755)
                if run(f'sha256sum {target}').split()[0] != digest(path):
                    raise RuntimeError(f'Upload hash mismatch: {name}')
            rollback = '#!/bin/sh\nset -eu\n/oem/drone/stop_policy.sh\n'
            for name, existed in prior_files.items():
                if existed:
                    rollback += (f'cp {release}/previous/{name} /oem/drone/{name}.new\n'
                                 f'chmod 755 /oem/drone/{name}.new\n'
                                 f'mv /oem/drone/{name}.new /oem/drone/{name}\n')
                else:
                    rollback += f'rm -f /oem/drone/{name}\n'
            rollback += 'sync\n/oem/drone/start_policy.sh\n'
            with sftp.file(f'{release}/rollback.sh', 'w') as f:
                f.write(rollback)
            sftp.chmod(f'{release}/rollback.sh', 0o755)
        finally:
            sftp.close()

        run('/oem/drone/stop_policy.sh')
        stopped = True
        installed = True
        for name in local:
            run(f'cp {release}/stage/{name} /oem/drone/{name}.new && '
                f'chmod 755 /oem/drone/{name}.new && mv /oem/drone/{name}.new /oem/drone/{name}')
            if run(f'sha256sum /oem/drone/{name}').split()[0] != digest(local[name]):
                raise RuntimeError(f'Installed hash mismatch: {name}')

        if args.no_mission:
            run('rm -f /oem/drone/mission_mode')
        elif args.mission:
            parts = []
            if args.mission_speed is not None:
                parts.append(f'{args.mission_speed:.2f}')
            if args.mission_low_battery is not None:
                if not parts:
                    parts.append('1.55')
                parts.append(f'{args.mission_low_battery:.2f}')
            content = ' '.join(parts)
            run(f"printf '%s\\n' {shlex.quote(content)} > /oem/drone/mission_mode")

        run('sync && /oem/drone/start_policy.sh')
        stopped = False
        deadline = time.monotonic() + 15
        after = {}
        while True:
            after = status()
            pids = run('pidof drone_shadow || true').split()
            if pids and after.get('pid') in pids and int(after.get('frame', '0')) >= 30:
                break
            if time.monotonic() > deadline:
                raise RuntimeError(f'Runtime did not start cleanly: {after}')
            time.sleep(0.5)

        report = {
            'installed_at': datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(),
            'release': release,
            'rollback_command': f'python3 tools/board_ssh.py {release}/rollback.sh',
            'sha256': {n: digest(p) for n, p in local.items()},
            'mission_mode': after.get('mission_mode', '0') == '1',
            'snapshot_active': after.get('snapshot_active'),
            'control_hz': after.get('control_hz'),
            'fps': after.get('fps'),
            'policy_hz': after.get('policy_hz'),
            'status': after,
        }
        (args.out / 'deployment.json').write_text(json.dumps(report, indent=2) + '\n')
        print(json.dumps({k: v for k, v in report.items() if k != 'status'}, indent=2))
    except BaseException:
        try:
            (args.out / 'failure-status.txt').write_text(run(
                'cat /tmp/drone-policy.status /tmp/drone-policy.stderr 2>/dev/null || true'))
        except Exception:
            pass
        if installed:
            run(f'{shlex.quote(release)}/rollback.sh')
        elif stopped:
            run('/oem/drone/start_policy.sh')
        raise
    finally:
        client.close()


if __name__ == '__main__':
    main()
