"""Exercise a zero-target PWM fix using the real MCU control code on a host."""

import argparse
import hashlib
import json
import re
import shutil
import subprocess
import tempfile
from pathlib import Path


ROOT = Path(__file__).resolve().parent.parent
USER = ROOT / 'firmware_work/stage4_pwm_capture/User'
FIELD_RUN = ROOT / 'stage4/results/2026-11-20-pwm-turn-1DKaCx/analysis.json'


def attested_substitute(source, old, new):
    if source.count(old) != 1:
        raise ValueError(f'Expected exactly one firmware anchor: {old!r}')
    return source.replace(old, new, 1)


def function(source, name):
    match = re.search(rf'^(?:void|int|float|u8) {name}\([^\n]*\)\s*\{{.*?^\}}',
                      source, flags=re.MULTILINE | re.DOTALL)
    if match is None:
        raise ValueError(f'Firmware function not found: {name}')
    return match[0]


def defines(path, names):
    source = path.read_text(encoding='latin-1')
    wanted = set(names.split())
    matches = {match[1]: match[0] for match in re.finditer(
        r'^#define[^\S\n]+(\w+)[^\S\n]+[^\n]+', source, re.MULTILINE) if match[1] in wanted}
    if matches.keys() != wanted:
        raise ValueError(f'Missing definitions in {path}: {wanted - matches.keys()}')
    return '\n'.join(matches.values())


def firmware_fragments(control, pid, motor, candidate):
    irq = function(control, 'TIMING_TIM_IRQHandler')
    if candidate:
        irq = attested_substitute(irq, 'u8 command_permitted, reset_pi;',
                                  'u8 command_permitted, reset_pi, has_motion_target;')
        irq = attested_substitute(irq, 'if (reset_pi) Motor_PI_Reset();',
                                  'has_motion_target = (command_left || command_right);\n'
                                  '        if (reset_pi || (command_permitted && !has_motion_target))\n'
                                  '            Motor_PI_Reset();')
        irq = attested_substitute(irq, 'Get_Motor_PWM();',
                                  'if (has_motion_target) {\n'
                                  '                Get_Motor_PWM();\n'
                                  '            } else {\n'
                                  '                MotorA.Motor_Pwm = 0;\n'
                                  '                MotorB.Motor_Pwm = 0;\n'
                                  '            }')
    return '\n\n'.join((
        re.search(r'^float Velocity_KP[^\n;]*;', pid, re.MULTILINE)[0],
        re.search(r'^static float left_pwm[^\n;]*;', pid, re.MULTILINE)[0],
        *(function(pid, n) for n in ('Motor_PI_Reset', 'Incremental_PI_Left', 'Incremental_PI_Right')),
        function(motor, 'Set_Pwm'),
        *(function(control, n) for n in ('target_limit_float', 'target_limit_int', 'PWM_Limit',
                                        'Get_Target_Encoder', 'Get_Motor_PWM')),
        'static volatile CommandWatchdog command_watchdog;\nstatic volatile u8 command_control_started;',
        *(function(control, n) for n in ('Control_CommandInit', 'Control_CommandFrame',
                                        'Control_CommandStatus')),
        irq,
    ))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cc', default='gcc', help='Host C compiler (GCC-compatible)')
    parser.add_argument('--compile-only', action='store_true',
                        help='Generate assembly for both variants without linking or running either one')
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    field = json.loads(FIELD_RUN.read_text(encoding='utf-8'))
    zero_windows = [r for r in field['frame_window'] if r['target_mask'] == 2
                    and not (r['left_encoder'] or r['right_encoder'])]
    measured_pwm = field['stationary_residual_pwm']
    if len(zero_windows) != 24 or not all(
            [r['left_pwm'], r['right_pwm']] == measured_pwm for r in zero_windows):
        raise ValueError('Field capture no longer matches the 24-window residual segment')
    control_dir = USER / 'CONTROL'
    paths = [control_dir / 'control.c', control_dir / 'pid.c',
             USER / 'HARDWARE/Motor/bsp_motor.c', control_dir / 'command_watchdog.inc',
             control_dir / 'command_watchdog.h']
    control, pid, motor = (p.read_text(encoding='latin-1') for p in paths[:3])
    setup = '\n'.join((
        defines(USER/'Header.h', 'Diff_Car Akm_Car Small_Tank_Car Big_Tank_Car'),
        defines(control_dir/'control.h', 'PWM_MAX PWM_MIN Diff_wheelspacing Akm_wheelspacing '
                'Small_Tank_wheelspacing Big_Tank_wheelspacing Akm_axlespacing SERVO_INIT Normal RC_ON'),
        defines(USER/'HARDWARE/usartx/usartx.h', 'PWM_CAPTURE_NONZERO_TARGET '
                'PWM_CAPTURE_ZERO_TARGET PWM_CAPTURE_NO_PERMIT'),
        f'#define FIELD_TICKS {sum(r["interval_ticks"] for r in zero_windows)}',
        f'#define FIELD_LEFT_PWM ({int(measured_pwm[0])})',
        f'#define FIELD_RIGHT_PWM ({int(measured_pwm[1])})',
    ))
    report = {
        'scope': 'Host C test, actual control/PI/PWM functions and watchdog, stubbed peripheral IO. '
                 'Candidate applied to a temporary copy only. Field replay seeds observed PWM and zero error; '
                 'it does not model wheel or chassis motion.',
        'field_session': field['test_id'], 'field_windows': len(zero_windows), 'field_pwm': measured_pwm,
        'source_sha256': {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},
        'compiler': subprocess.check_output([args.cc, '--version'], text=True).splitlines()[0],
        'compile_only': args.compile_only,
        'cases': {},
    }
    with tempfile.TemporaryDirectory(prefix='zero-target-pwm-') as temp:
        work = Path(temp)
        (work/'fixture_config.h').write_text(setup+'\n', encoding='ascii')
        harness = ROOT/'firmware_work/tests/zero_target_pwm_host.c'
        for path in (*paths[3:], harness):
            shutil.copyfile(path, work/path.name)
        for name, candidate in (('original', False), ('zero_target_candidate', True)):
            (work/'control_under_test.inc').write_text(firmware_fragments(control, pid, motor, candidate),
                                                     encoding='latin-1')
            command = [args.cc, '-std=c99', '-O2', '-Wall', '-Wextra', '-Werror',
                       f'-DPWM_FIX={int(candidate)}', harness.name]
            if args.compile_only:
                subprocess.run([*command, '-S', '-o', f'{name}.s'], cwd=work, check=True)
                report['cases'][name] = 'Assembly generated; test binary was not run'
            else:
                exe = work / f'{name}.exe'
                subprocess.run([*command, '-lm', '-o', exe.name], cwd=work, check=True)
                report['cases'][name] = subprocess.check_output([str(exe)], text=True).splitlines()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    print(json.dumps(report['cases'], indent=2))


if __name__ == '__main__':
    main()
