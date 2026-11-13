#!/usr/bin/env python3
"""Measure the existing RV1103 service without changing its mode or workload."""
import argparse
from datetime import datetime
from zoneinfo import ZoneInfo
import json
import os
from pathlib import Path
import statistics
import time

import paramiko

COMMAND = r'''
pid=$(cat /run/drone-policy.pid)
for file in /proc/stat /proc/meminfo /proc/$pid/stat /proc/$pid/status /proc/uptime /tmp/drone-policy.status /sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq; do
    printf '\nFILE %s\n' "$file"
    cat "$file" 2>/dev/null || true
done
'''

def capture(client):
    started=time.monotonic()
    _,out,err=client.exec_command(COMMAND,timeout=8)
    text=out.read().decode();error=err.read().decode()
    if out.channel.recv_exit_status():raise RuntimeError(error or text)
    sections={}
    for block in text.split('\nFILE ')[1:]:
        name,_,data=block.partition('\n');sections[name]=data
    status=dict(line.split('=',1) for line in sections['/tmp/drone-policy.status'].splitlines() if '=' in line)
    pid=status['pid'];stat=sections[f'/proc/{pid}/stat']
    fields=stat[stat.rfind(')')+2:].split()
    memory={line.split(':',1)[0]:int(line.split()[1]) for line in sections['/proc/meminfo'].splitlines()}
    process={line.split(':',1)[0]:int(line.split()[1]) for line in sections[f'/proc/{pid}/status'].splitlines() if line.startswith(('VmRSS:','VmHWM:'))}
    ticks=list(map(int,sections['/proc/stat'].splitlines()[0].split()[1:9]))
    return {'time':(started+time.monotonic())/2,'pid':pid,'cpu_ticks':ticks,
            'process_ticks':int(fields[11])+int(fields[12]),'memory_kib':memory,
            'process_memory_kib':process,'status':status,
            'cpu_khz':sections.get('/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq','').strip()}

def distribution(values):
    return {'mean':round(statistics.mean(values),2),'min':round(min(values),2),'max':round(max(values),2)}

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--host',default='172.32.0.93')
    ap.add_argument('--user',default='root')
    ap.add_argument('--password',default=os.environ.get('DRONE_SSH_PASSWORD','luckfox'))
    ap.add_argument('--seconds',type=int,default=60)
    ap.add_argument('--interval',type=float,default=2)
    ap.add_argument('--out',type=Path,default=Path('artifacts/rv1103-performance.json'))
    args=ap.parse_args()
    if args.seconds<5 or args.interval<=0:ap.error('seconds must be >=5 and interval positive')
    c=paramiko.SSHClient();c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(args.host,username=args.user,password=args.password,timeout=8,allow_agent=False,look_for_keys=False)
    try:
        _,o,_=c.exec_command('getconf CLK_TCK 2>/dev/null || true')
        ticks_text=o.read().decode().strip()
        if not ticks_text:
            # Linux AT_CLKTCK is provided in the ARMv7 process auxiliary vector.
            _,o,_=c.exec_command('cat /proc/self/auxv')
            import struct
            aux=o.read()
            ticks=next(value for tag,value in struct.iter_unpack('<II',aux) if tag==17)
        else:ticks=int(ticks_text)
        rows=[capture(c)];deadline=rows[0]['time']+args.seconds
        while time.monotonic()<deadline:
            time.sleep(min(args.interval,max(0,deadline-time.monotonic())))
            rows.append(capture(c))
            if len(rows)%10==0:print(f"Captured {rows[-1]['time']-rows[0]['time']:.0f}s, pid={rows[-1]['pid']}, frame={rows[-1]['status'].get('frame')}",flush=True)
    finally:c.close()
    if len({r['pid'] for r in rows})!=1:raise RuntimeError('runtime restarted during benchmark; inspect service')
    cpu=[];system=[]
    for previous,current in zip(rows,rows[1:]):
        elapsed=current['time']-previous['time']
        cpu.append(100*(current['process_ticks']-previous['process_ticks'])/ticks/elapsed)
        delta=[b-a for a,b in zip(previous['cpu_ticks'],current['cpu_ticks'])]
        system.append(100*(1-(delta[3]+delta[4])/sum(delta)))
    first=rows[0]['status'];last=rows[-1]['status']
    elapsed=(int(last['uptime_ms'])-int(first['uptime_ms']))/1000
    result={'measured_at':datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(),'host':args.host,
      'duration_s':round(rows[-1]['time']-rows[0]['time'],2),'samples':len(rows),
      'clock_ticks_per_second':ticks,'mode':last['mode'],'control_state':last['control_state'],
      'process_cpu_percent':distribution(cpu),'system_cpu_percent':distribution(system),
      'process_rss_kib':distribution([r['process_memory_kib']['VmRSS'] for r in rows]),
      'process_peak_rss_kib':max(r['process_memory_kib']['VmHWM'] for r in rows),
      'system_available_kib':distribution([r['memory_kib']['MemAvailable'] for r in rows]),
      'system_total_kib':rows[-1]['memory_kib']['MemTotal'],
      'frames_per_second':round((int(last['frame'])-int(first['frame']))/elapsed,2),
      'policy_hz':round((int(last['policy_count'])-int(first['policy_count']))/elapsed,2),
      'capture_dropped_delta':int(last['capture_dropped'])-int(first['capture_dropped']),
      'rc_tx_hz':round((int(last['rc_tx_count'])-int(first['rc_tx_count']))/elapsed,2),
      'rc_ack_hz':round((int(last['rc_ack_count'])-int(first['rc_ack_count']))/elapsed,2),
      'msp_error_delta':int(last['msp_errors'])-int(first['msp_errors']),
      'rc_error_delta':int(last['rc_tx_errors'])-int(first['rc_tx_errors']),
      'target_valid_samples':sum(r['status'].get('target_valid')=='1' for r in rows),
      'gyro_age_ms':distribution([int(r['status']['gyro_age_ms']) for r in rows]),
      'attitude_age_ms':distribution([int(r['status']['attitude_age_ms']) for r in rows]),
      'modes_age_ms':distribution([int(r['status']['modes_age_ms']) for r in rows]),
      'cpu_khz':sorted({r['cpu_khz'] for r in rows}),
      'limits':'Existing policy service and camera; receiver failsafe may block policy actions. No preview, arming, motor or stress commands were issued.',
      'raw':rows}
    args.out.parent.mkdir(parents=True,exist_ok=True)
    args.out.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k!='raw'},ensure_ascii=False,indent=2))
    print('Saved:',args.out)

if __name__=='__main__':main()
