#!/usr/bin/env python3
import sys, paramiko
host = "172.32.0.93"; user = "root"; pw = "luckfox"
c = paramiko.SSHClient(); c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect(host, username=user, password=pw, timeout=5, banner_timeout=5, auth_timeout=5, allow_agent=False, look_for_keys=False)
cmd = " ".join(sys.argv[1:]) or "echo ok"
stdin, stdout, stderr = c.exec_command(cmd, timeout=30)
out = stdout.read().decode(errors="replace"); err = stderr.read().decode(errors="replace"); rc = stdout.channel.recv_exit_status()
print(out, end="")
if err:
    print(err, end="", file=sys.stderr)
sys.exit(rc)