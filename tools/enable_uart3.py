#!/usr/bin/env python3
"""Enable the RV1103 UART3 overlay and verify the onboard MTF02 reader."""
from datetime import datetime
import json
import os
from pathlib import Path
import time
from zoneinfo import ZoneInfo

import paramiko


def main():
    root = Path(__file__).resolve().parents[1]
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect("172.32.0.93", username="root",
                   password=os.environ.get("DRONE_SSH_PASSWORD", "luckfox"),
                   timeout=8, allow_agent=False, look_for_keys=False)

    def run(command, timeout=30):
        _, out, err = client.exec_command(command, timeout=timeout)
        text = out.read().decode(errors="replace")
        error = err.read().decode(errors="replace")
        code = out.channel.recv_exit_status()
        if code:
            raise RuntimeError(f"command failed ({code}): {command}\n{text}\n{error}")
        return text

    def read_status():
        return dict(line.split("=", 1) for line in
                    run("cat /tmp/drone-policy.status").splitlines() if "=" in line)

    release = "/root/drone-camera-releases/uart3-enable-" + datetime.now(
        ZoneInfo("Asia/Shanghai")).strftime("%Y%m%d-%H%M%S")
    overlay = "/sys/kernel/config/device-tree/overlays/uart3"
    mutated = False
    try:
        before = read_status()
        if (before.get("armed") != "0" or before.get("override_active") != "0" or
                before.get("control_state") == "policy_active"):
            raise RuntimeError("UART changes require disarmed state with MSP override off")
        if before.get("mtf_open") == "1":
            raise RuntimeError("MTF UART is already open")
        if run("cat /proc/device-tree/serial@ff4d0000/status").strip("\x00\n ") != "disabled":
            raise RuntimeError("UART3 device-tree node is not disabled; refusing duplicate setup")
        run("test ! -e /dev/ttyS3 && test ! -e " + overlay)

        sftp = client.open_sftp()
        try:
            sftp.put(str(root / "onboard/uart3.dts"), "/tmp/uart3.dts.new")
            sftp.put(str(root / "onboard/load_uart3.sh"), "/tmp/load_uart3.sh.new")
            sftp.put(str(root / "onboard/S99droneuart"), "/tmp/S99droneuart.new")
        finally:
            sftp.close()

        run("mv /tmp/uart3.dts.new /tmp/uart3.dts && "
            "dtc -@ -I dts -O dtb -o /tmp/uart3.dtbo /tmp/uart3.dts")
        compiled = run("dtc -I dtb -O dts /tmp/uart3.dtbo")
        if ('target-path = "/serial@ff4d0000"' not in compiled or
                'status = "okay"' not in compiled):
            raise RuntimeError("compiled overlay does not enable the UART3 target")

        run("test ! -e " + release)
        run("mkdir -p " + release + "/previous")
        run("cp -p /etc/init.d/S99droneuart " +
            release + "/previous/S99droneuart")
        run("cp /tmp/drone-policy.status " + release + "/status-before.txt")
        run("cp /tmp/uart3.dts " + release + "/uart3.dts && "
            "cp /tmp/uart3.dtbo " + release + "/uart3.dtbo")

        rollback = f'''#!/bin/sh
set -eu
/oem/drone/stop_policy.sh
if [ -d {overlay} ]; then
    echo 0 > {overlay}/status || true
    rmdir {overlay}
fi
cp {release}/previous/S99droneuart /etc/init.d/S99droneuart.new
chmod 755 /etc/init.d/S99droneuart.new
mv /etc/init.d/S99droneuart.new /etc/init.d/S99droneuart
rm -f /oem/drone/load_uart3.sh /oem/drone/uart3.dtbo /oem/drone/uart3.dts
sync
/oem/drone/start_policy.sh
'''
        sftp = client.open_sftp()
        try:
            with sftp.file(release + "/rollback.sh", "w") as f:
                f.write(rollback)
            sftp.chmod(release + "/rollback.sh", 0o755)
        finally:
            sftp.close()

        run("cp /tmp/uart3.dts /oem/drone/uart3.dts.new && "
            "mv /oem/drone/uart3.dts.new /oem/drone/uart3.dts && "
            "cp /tmp/uart3.dtbo /oem/drone/uart3.dtbo.new && "
            "chmod 600 /oem/drone/uart3.dtbo.new && "
            "mv /oem/drone/uart3.dtbo.new /oem/drone/uart3.dtbo && "
            "cp /tmp/load_uart3.sh.new /oem/drone/load_uart3.sh.new && "
            "chmod 755 /oem/drone/load_uart3.sh.new && "
            "mv /oem/drone/load_uart3.sh.new /oem/drone/load_uart3.sh && "
            "cp /tmp/S99droneuart.new /etc/init.d/S99droneuart.new && "
            "chmod 755 /etc/init.d/S99droneuart.new && "
            "mv /etc/init.d/S99droneuart.new /etc/init.d/S99droneuart && sync")
        mutated = True

        run("cp /oem/drone/load_uart3.sh " + release + "/load_uart3.sh && "
            "cp /etc/init.d/S99droneuart " + release + "/S99droneuart")
        run("/oem/drone/load_uart3.sh")
        node_info = run("ls -l /dev/ttyS3 && cat " + overlay +
                        "/status && cat /proc/tty/driver/serial")
        if "ttyS3" not in node_info or "16550A" not in node_info:
            raise RuntimeError("UART3 overlay did not register the serial device")

        run("/oem/drone/stop_policy.sh")
        run("/oem/drone/start_policy.sh", timeout=30)
        deadline = time.monotonic() + 30
        after = {}
        while time.monotonic() < deadline:
            try:
                after = read_status()
                if after.get("mtf_open") == "1" and int(after.get("frame", "0")) >= 100:
                    break
            except Exception:
                pass
            time.sleep(0.5)
        if (after.get("armed") != "0" or after.get("override_active") != "0" or
                after.get("control_state") == "policy_active"):
            raise RuntimeError("runtime did not return to its protected, disarmed state")
        if after.get("mtf_open") != "1":
            raise RuntimeError("UART3 exists but the onboard MTF reader could not open it")

        sample_deadline = time.monotonic() + 10
        while time.monotonic() < sample_deadline:
            after = read_status()
            if int(after.get("mtf_frames", "0")) > 0:
                break
            time.sleep(1)

        print(json.dumps({
            "release": release,
            "rollback_command": f"python3 tools/board_ssh.py {release}/rollback.sh",
            "uart3_overlay": node_info,
            "status": {key: after.get(key) for key in (
                "pid", "uptime_ms", "frame", "fps", "armed", "override_active",
                "fc_failsafe", "control_state", "snapshot_protocol_version", "mtf_device",
                "mtf_open", "mtf_frames", "mtf_checksum_errors", "mtf_valid", "mtf_age_ms",
                "mtf_distance_mm", "mtf_flow_quality", "position_hold_active",
                "position_hold_failed", "battery_volts", "mapping_state")},
            "mtf_data_seen": int(after.get("mtf_frames", "0")) > 0,
            "persistent_loader": "/etc/init.d/S99droneuart -> /oem/drone/load_uart3.sh",
        }, indent=2))
    except BaseException:
        if mutated:
            try:
                run(release + "/rollback.sh", timeout=40)
            except Exception as rollback_error:
                print("AUTOMATIC ROLLBACK FAILED:", rollback_error)
        raise
    finally:
        client.close()


if __name__ == "__main__":
    main()
