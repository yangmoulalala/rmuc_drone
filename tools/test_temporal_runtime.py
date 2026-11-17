"""Validate the integrated temporal runtime and reject legacy input dimensions."""
import argparse
from pathlib import Path
import subprocess
import tempfile


def main():
    root=Path(__file__).resolve().parents[1]
    ap=argparse.ArgumentParser();ap.add_argument('--candidate',type=Path,
        default=root/'onboard')
    args=ap.parse_args();header=(args.candidate/'policy.h').resolve()
    build=root/'onboard/build/native';build.mkdir(parents=True,exist_ok=True)
    # Follow the maintained build source list, including concurrent UART,
    # safety and recorder modules; do not keep a second stale linker recipe.
    common = next(line.split('=', 1)[1].split() for line in
                  (root/'onboard/Makefile').read_text().splitlines()
                  if line.startswith('COMMON ='))
    sources=['drone_shadow.c', *common]
    command=['cc','-O2','-std=gnu99','-Wall','-Wextra','-Werror','-pthread','-include',str(header)]
    binary=build/'temporal_input_guard_test'
    subprocess.run(command+[str(root/'onboard'/p) for p in sources]+['-lm','-o',str(binary)],check=True)
    result=subprocess.run([str(binary),'--input','/nonexistent-temporal-guard-frame'],capture_output=True,text=True)
    assert result.returncode==1 and 'cannot read NV12 frame' in result.stderr, result.stderr
    subprocess.run(['make','-C',str(root/'onboard'),'test','arm'],check=True)
    # A synthetic 42-input header must fail before opening camera or UART.
    with tempfile.TemporaryDirectory(prefix='drone-dimension-') as tmp:
        stub=Path(tmp)/'wrong.h'
        stub.write_text('''#define ACME_POLICY_H
#define POLICY_OBS_DIM 42
#define POLICY_HIDDEN 1
#define POLICY_OUT_DIM 4
static const float ACME_POLICY_obs_mean[42]={0}, ACME_POLICY_obs_std[42]={1};
static const float ACME_POLICY_W1[42]={0}, ACME_POLICY_b1[1]={0};
static const float ACME_POLICY_W2[1]={0}, ACME_POLICY_b2[1]={0};
static const float ACME_POLICY_W3[4]={0}, ACME_POLICY_b3[4]={0};
''')
        wrong=build/'wrong_input_guard_test'
        subprocess.run(['cc','-O2','-std=gnu99','-Wall','-Wextra','-Werror','-pthread','-include',str(stub)]+
            [str(root/'onboard'/p) for p in sources]+['-lm','-o',str(wrong)],check=True)
        rejected=subprocess.run([str(wrong),'--input','/nonexistent-frame'],capture_output=True,text=True)
        assert rejected.returncode==2 and 'model=42, frontend=142' in rejected.stderr
    compiler=root/'.toolchains/arm-rockchip830-linux-uclibcgnueabihf/bin/arm-rockchip830-linux-uclibcgnueabihf-gcc'
    if compiler.exists():
        arm=root/'onboard/build/arm';arm.mkdir(parents=True,exist_ok=True)
        subprocess.run([str(compiler),'-O2','-std=gnu99','-Wall','-Wextra','-Werror',
            '-c',str(args.candidate/'temporal_obs.c'),'-o',str(arm/'temporal_obs.o')],check=True)
        subprocess.run([str(compiler),'-O2','-std=gnu99','-Wall','-Wextra','-Werror',
            '-include',str(header),'-c',str(root/'onboard/policy_runtime.c'),
            '-o',str(arm/'temporal_policy_runtime.o')],check=True)
    print('PASS: 142-input candidate accepted, legacy dimension rejected before hardware access, session/command regression and full ARM build')

if __name__=='__main__':main()
