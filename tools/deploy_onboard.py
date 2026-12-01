#!/usr/bin/env python3
"""Install a built runtime while disarmed, preserving a board rollback.

Does not modify FC settings, camera drivers or calibration. Granting camera
policy approval requires --approve-camera-policy. Checks the disarmed FC via
an exclusive read-only MSP probe before replacing installed files.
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
    ap.add_argument('--approve-camera-policy', action='store_true',
                    help='Install the user-authorized RAW640/s55 camera approval')
    args = ap.parse_args()
    root = Path(__file__).resolve().parents[1]
    active = json.loads((root/'cfg/current-policy.json').read_text())
    local = {name: root/'onboard/build/arm'/name for name in
             ('drone_shadow', 'fc_setup', 'viewer_stream', 'flight_recorder_worker')}
    local['camera_config.sh'] = root/'onboard/camera_config.sh'
    local['policy_supervisor.sh'] = root/'onboard/policy_supervisor.sh'
    approval_name = 'camera_policy_approval_raw10_640x480'
    if args.approve_camera_policy:
        approval_path = root/'cfg/camera-policy-approval-raw640-s55.txt'
        expected = ['DRONE_CAMERA_POLICY_V1', 'raw10', '640', '480',
                    active['camera_model_sha256'], active['policy_id']]
        if approval_path.read_text().split() != expected:
            raise RuntimeError('Approval does not match the active camera/policy')
        if digest(root/'onboard/policy.h') != active['policy_header_sha256']:
            raise RuntimeError('Local policy header differs from current-policy.json')
        local[approval_name] = approval_path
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
        existing_approval = bool(run(f'test ! -e /oem/drone/{approval_name} || echo present').strip())
        expected_approval = args.approve_camera_policy or existing_approval
        if expected_approval:
            camera_hash = run('sha256sum /oem/drone/camera_model_raw10_640x480').split()[0]
            if camera_hash != active['camera_model_sha256']:
                raise RuntimeError('Board camera file differs from the accepted model')
            if owners and before.get('pixel_format') != 'raw10':
                raise RuntimeError('RAW640 approval requires the RAW10 capture mode')
        run(f'mkdir -p {release}/previous {release}/stage')
        prior_files = {}
        for name in local:
            prior_files[name] = bool(run(f'test ! -e /oem/drone/{name} || echo present').strip())
            if prior_files[name]:
                run(f'cp /oem/drone/{name} {release}/previous/')
        (args.out/'board-hashes-before.txt').write_text(run(
            'sha256sum /oem/drone/drone_shadow /oem/drone/fc_setup /oem/drone/camera_model_raw10_640x480'))
        sftp = client.open_sftp()
        try:
            for name in ('drone-policy.log', 'drone-policy.log.1', 'drone-policy.stderr',
                         'drone-supervisor.log', 'drone-hold.jsonl', 'drone-hold.jsonl.1'):
                try:
                    sftp.get('/tmp/'+name, str(args.out/('before-'+name)))
                except FileNotFoundError:
                    pass
            for name in ('drone-flight.jsonl', 'drone-flight.jsonl.1'):
                try:
                    sftp.get('/userdata/'+name, str(args.out/('before-'+name)))
                except FileNotFoundError:
                    pass
            for name, path in local.items():
                target = f'{release}/stage/{name}'
                sftp.put(str(path), target)
                sftp.chmod(target, 0o644 if name == approval_name else 0o755)
                if run(f'sha256sum {target}').split()[0] != digest(path):
                    raise RuntimeError(f'Upload hash mismatch: {name}')
            rollback = f'''#!/bin/sh
set -eu
/oem/drone/stop_policy.sh
'''
            for name, existed in prior_files.items():
                if existed:
                    mode = '644' if name == approval_name else '755'
                    rollback += (f'cp {release}/previous/{name} /oem/drone/{name}.new\n'
                                 f'chmod {mode} /oem/drone/{name}.new\n'
                                 f'mv /oem/drone/{name}.new /oem/drone/{name}\n')
                else:
                    rollback += f'rm -f /oem/drone/{name}\n'
            rollback += 'sync\n'+('/oem/drone/start_policy.sh\n' if was_running else '')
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
        bf = 'fc_variant=4254464c' in probe
        required = ('rc_tuning', 'rc_deadband', 'rx_config', 'battery_state') if bf else (
            'rc_tuning', 'rc_deadband', 'rate_dynamics', 'analog')
        for key in required:
            if f'{key}=unavailable' in probe or f'{key}=' not in probe:
                raise RuntimeError(f'FC profile is unavailable: {key}')
        interface = run(f'{release}/stage/fc_setup --read-control-interface')
        (args.out/'fc-control-interface.txt').write_text(interface)
        if 'snapshot_protocol=2 snapshot_ok=1 ' not in interface:
            raise RuntimeError('Flash the matching snapshot-v2 FC firmware before installing this runtime')
        if bf and 'telemetry_interface=betaflight_snapshot_v2 telemetry_ok=1 atomic_snapshot=1 ' not in interface:
            raise RuntimeError('Betaflight must provide the verified companion snapshot-v2 interface')
        installed = True  # Partial replacement must also trigger rollback.
        for name in local:
            mode = '644' if name == approval_name else '755'
            run(f'cp {release}/stage/{name} /oem/drone/{name}.new && '
                f'chmod {mode} /oem/drone/{name}.new && mv /oem/drone/{name}.new /oem/drone/{name}')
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
                or after.get('camera_model_stage') != 'bench'
                or after.get('camera_policy_approved') != str(int(expected_approval))
                or after.get('camera_calibrated') != str(int(expected_approval))
                or after.get('camera_sensor_roll_deg') != str(active['runtime_camera_sensor_roll_deg'])
                or after.get('snapshot_protocol_version') != '2'
                or after.get('snapshot_active') != '1'
                or after.get('feedback_requested_hz') != '100'
                or after.get('rc_requested_hz') != '70.0'
                or after.get('policy_requested_hz') != '70.0'
                or after.get('flight_recorder_active') != '1'
                or after.get('viewer_publisher_active') != '1'
                or after.get('policy_nice') != '-10'
                or int(after.get('flight_recorder_submitted', '0')) < 1):
            raise RuntimeError('Unexpected runtime state during disarmed install')
        (args.out/'policy-log.jsonl').write_text(run('cat /tmp/drone-policy.log'))
        if not was_running:
            run('/oem/drone/stop_policy.sh')
        report = {'installed_at': datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(),
                  'release': release, 'rollback_command': f'python3 tools/board_ssh.py {release}/rollback.sh',
                  'sha256': {n: digest(p) for n, p in local.items()}, 'status': after,
                  'service_restored': 'running' if was_running else 'stopped',
                  'camera_policy_approved': bool(expected_approval),
                  'scope': 'user-authorized camera policy output' if args.approve_camera_policy else 'runtime update preserving camera approval',
                  'limits': 'Disarmed installation only; no ARM, takeover switching or flight performed'}
        (args.out/'deployment.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2))
    except BaseException:
        try:
            (args.out/'failure-status.txt').write_text(run(
                'cat /tmp/drone-policy.status /tmp/drone-policy.stderr; pidof drone_shadow || true'))
            (args.out/'failure-log.jsonl').write_text(run('cat /tmp/drone-policy.log'))
        except Exception:
            pass
        if installed:
            run(f'{shlex.quote(release)}/rollback.sh')
        elif stopped and was_running:
            run('/oem/drone/start_policy.sh')
        raise
    finally:
        client.close()


if __name__ == '__main__':
    main()
