"""Run the actual C++ tuning runners on a host compiler, without robot hardware."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess

ROOT = Path(__file__).resolve().parent
parser = argparse.ArgumentParser()
parser.add_argument('--compiler', help='Path to a host g++ supporting C++14')
args = parser.parse_args()
compiler = args.compiler or shutil.which('g++')
if not compiler:
    candidates = list((Path.home() / '.platformio/packages/toolchain-gccmingw32').glob('**/g++.exe'))
    compiler = str(candidates[0]) if candidates else None
if not compiler:
    parser.error('No host g++; pass --compiler PATH or install platformio/toolchain-gccmingw32')
build = ROOT / '.build'
build.mkdir(exist_ok=True)
env = dict(os.environ)
env['PATH'] = str(Path(compiler).resolve().parent) + os.pathsep + env.get('PATH', '')
for with_tof, name in enumerate(('motor_pid_tuning', 'motor_tof_pid_tuning')):
    project = ROOT.parent / name
    exe = build / (name + ('.exe' if os.name == 'nt' else ''))
    command = [compiler, '-std=c++14', '-Wall', '-Wextra', '-Werror',
               f'-DTEST_WITH_TOF={with_tof}', '-I' + str(ROOT / 'host_stubs'),
               '-I' + str(project / 'include'), str(ROOT / 'runner_test.cpp'),
               str(project / 'src/pid.cpp')]
    if with_tof:
        command.append(str(project / 'src/wall_pid.cpp'))
    subprocess.run(command + ['-o', str(exe)], check=True, env=env)
    subprocess.run([str(exe)], check=True, env=env)
