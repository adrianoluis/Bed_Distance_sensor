#!/usr/bin/env python3
"""Run BDsensor.py inside a real Klipper checkout against a simulated bed.

    run.py <klipper dir>

The checkout needs a firmware dictionary (out/klipper.dict) built for an
STM32F446 with BD_sensor.c, and Klipper's Python requirements installed. It is
copied to a temporary directory and not modified.
"""
import concurrent.futures
import os
import re
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
PLUGIN = os.environ.get('BDSENSOR_PY',
                        os.path.join(HERE, '..', '..', 'BDsensor.py'))
TIMEOUT = 120
Z_OFFSET = -0.06
HOME = ['contactless 5.0', 'contact 3.0']
PROBE = ['contactless 3.0']
TOUCH = ['contact 3.0']

# name: (gcode, expected Z moves, {check: expected true nozzle height},
#        expected twist correction, if any)
# After PROBE only the nozzle height is checked: batch mode probes all the way
# to position_min, which leaves Klipper's own Z meaningless.
SCENARIOS = {
    'home': ("""
        G28
        SIM_CHECK NAME=homed
        G1 Z0.2 F300
        SIM_CHECK NAME=first_layer
        G28 Z
        SIM_CHECK NAME=rehomed""",
        HOME * 2, {'homed': 5., 'first_layer': .2, 'rehomed': 5.}),
    'probe': ("""
        G28
        PROBE
        SIM_CHECK NAME=probe""",
        HOME + PROBE, {'probe': 1.2}),
    'probe_accuracy': ("""
        G28
        PROBE_ACCURACY SAMPLES=3
        G28 Z
        SIM_CHECK NAME=rehomed""",
        HOME + PROBE * 3 + HOME, {'rehomed': 5.}),
    'gantry_tilt': ("""
        G28
        BDSENSOR_SET QGL_TILT_PROBE=1
        QUAD_GANTRY_LEVEL
        G28 Z
        SIM_CHECK NAME=rehomed""",
        HOME + PROBE * 4 + HOME, {'rehomed': 5.}),
    'gantry_scan': ("""
        G28
        BDSENSOR_SET QGL_TILT_PROBE=0
        QUAD_GANTRY_LEVEL HORIZONTAL_MOVE_Z=1
        SIM_CHECK NAME=levelled
        G28 Z
        SIM_CHECK NAME=rehomed""",
        HOME * 2, {'levelled': 1., 'rehomed': 5.}),
    'mesh': ("""
        G28
        BED_MESH_CALIBRATE
        G1 X100 Y100 Z3 F3000
        SIM_CHECK NAME=moved""",
        HOME, {'moved': 3.}),
    'calibrate': ("""
        G28
        M102 S-6
        G28 Z
        SIM_CHECK NAME=rehomed""",
        HOME * 2, {'rehomed': 5.}),
    'calibrate_unhomed': ("""
        M102 S-6
        G28 Z
        SIM_CHECK NAME=homed""",
        ['contact 3.0'] + HOME, {'homed': 5.}),
    # The sensor error grows by 0.14mm from front to back
    'twist': ("""
        G28
        SIM_BED TILT=0.0005 UNEVEN=0.2
        BDSENSOR_TWIST_CALIBRATE AXIS=Y POINTS=5 SAMPLES=2
        SIM_CHECK NAME=calibrated
        G1 X175 Y30 Z1 F3000
        SIM_SCAN
        G1 Y120
        SIM_SCAN
        G1 Y290
        SIM_SCAN
        G1 X100 Y100 Z3 F3000
        SIM_CHECK NAME=moved""",
        HOME + TOUCH * 12, {'calibrated': 5., 'moved': 3.},
        [-.07, -.035, 0., .035, .07]),
    'twist_flat': ("""
        G28
        SIM_BED UNEVEN=0.2
        BDSENSOR_TWIST_CALIBRATE AXIS=Y POINTS=5 SAMPLES=1
        SIM_CHECK NAME=calibrated""",
        HOME + TOUCH * 6, {'calibrated': 5.}, [0.] * 5),
}


def run(klipper, name, gcode):
    base = os.path.join(klipper, 'sim-' + name)
    with open(base + '.gcode', 'w') as f:
        f.write('\n'.join(line.strip() for line in gcode.splitlines()) + '\n')
    try:
        proc = subprocess.run(
            [sys.executable, 'klippy/klippy.py',
             os.path.join(HERE, 'printer.cfg'), '-i', base + '.gcode',
             '-o', os.devnull, '-d', 'out/klipper.dict', '-l', base + '.log'],
            cwd=klipper, timeout=TIMEOUT, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, text=True)
        status = proc.returncode, proc.stdout
    except subprocess.TimeoutExpired:
        status = 'timeout', ''
    log = ''
    if os.path.exists(base + '.log'):
        with open(base + '.log') as f:
            log = f.read()
    return status, log


def verify(status, log, moves, checks, twist=()):
    errors = []
    if status[0] != 0:
        errors.append("klippy exit status %s" % (status[0],))
    if 'Traceback' in log:
        errors.append("traceback in log")
    got = re.findall(r'SIM move (\S+ \S+)', log)
    if got != moves:
        errors.append("Z moves %s, expected %s" % (got, moves))
    seen = {n: (float(z), float(h)) for n, z, h in
            re.findall(r'SIM check (\S+) z=(\S+) nozzle=(\S+)', log)}
    for name, height in checks.items():
        if name not in seen:
            errors.append("never reached check '%s'" % name)
            continue
        z, nozzle = seen[name]
        if abs(nozzle - height) > .1:
            errors.append("%s: nozzle at %.3f, expected about %.2f"
                          % (name, nozzle, height))
        if name != 'probe' and abs(z - nozzle - Z_OFFSET) > .03:
            errors.append("%s: Z is off by %.3f, expected %.3f"
                          % (name, z - nozzle, Z_OFFSET))
    scans = [float(z) for z in re.findall(r'SIM scan error (\S+)', log)]
    if scans and max(scans) - min(scans) > .02:
        errors.append("corrected bed heights are off by %s" % (scans,))
    got = re.findall(r'SIM twist \S+ (.*)', log)
    got = [float(z) for z in got[-1].split()] if got else []
    if (len(got) != len(twist)
            or any(abs(g - t) > .01 for g, t in zip(got, twist))):
        errors.append("twist correction %s, expected %s" % (got, list(twist)))
    return errors


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    source = os.path.abspath(sys.argv[1])
    if not os.path.exists(os.path.join(source, 'out', 'klipper.dict')):
        sys.exit("no out/klipper.dict in %s, build the firmware first"
                 % source)
    failed = 0
    with tempfile.TemporaryDirectory() as tmp:
        klipper = os.path.join(tmp, 'klipper')
        shutil.copytree(os.path.join(source, 'klippy'),
                        os.path.join(klipper, 'klippy'),
                        ignore=shutil.ignore_patterns('BDsensor.py',
                                                      '__pycache__'))
        os.mkdir(os.path.join(klipper, 'out'))
        shutil.copy(os.path.join(source, 'out', 'klipper.dict'),
                    os.path.join(klipper, 'out'))
        extras = os.path.join(klipper, 'klippy', 'extras')
        shutil.copy(PLUGIN, os.path.join(extras, 'BDsensor.py'))
        shutil.copy(os.path.join(HERE, 'bdsensor_sim.py'), extras)
        # Build the C helper once, before the parallel runs need it
        subprocess.run([sys.executable, '-c',
                        'import chelper; chelper.get_ffi()'],
                       cwd=os.path.join(klipper, 'klippy'), check=True)
        with concurrent.futures.ThreadPoolExecutor(
                min(4, os.cpu_count() or 1)) as pool:
            jobs = {name: pool.submit(run, klipper, name, scenario[0])
                    for name, scenario in SCENARIOS.items()}
            for name, job in jobs.items():
                (status, log) = job.result()
                errors = verify(status, log, *SCENARIOS[name][1:])
                print("%-4s %s" % ('FAIL' if errors else 'ok', name))
                for error in errors:
                    print("     " + error)
                if errors:
                    failed += 1
                    print('\n'.join('     | ' + line for line in
                                    (status[1] + log).splitlines()[-25:]))
    print("%d of %d scenarios passed" % (len(SCENARIOS) - failed,
                                         len(SCENARIOS)))
    sys.exit(bool(failed))


if __name__ == '__main__':
    main()
