"""run.ps1's and run.sh's `doors` target, through the launchers' own dry runs
(they print the command instead of running it, so nothing starts).

  run doors -Seed 2 -Size 13 -Headless   cd to this checkout, doors/show_doors.py with
                                         --size 13 --state 2 --vis 0, under the pipeline lock
  run doors -Seed [1, 3]                 one command per state, with the window, size 05
  run doors -Draw boxels                 the flag is dropped with the doors note
  run doors                              no -Seed: a state from 1 to 10 is drawn and named

The run.ps1 calls share one PowerShell 7 call through WSL's interop (pwsh.exe,
with -NoProfile) and skip without it, as tests/test_run_wumpus_launcher.py does.
tests/test_doors_view.py has the run_procs.sh test (a doors run listed and
ended by its own text).
"""
import platform
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
RUN_PS1 = ROOT / 'run.ps1'

_IN_WSL = 'microsoft' in platform.uname().release.lower()
_ON_DRIVE = re.match(r'^/mnt/[a-z]/', str(ROOT)) is not None
_PWSH = shutil.which('pwsh.exe') if _IN_WSL and _ON_DRIVE else None
needs_pwsh = pytest.mark.skipif(
    _PWSH is None, reason='needs pwsh.exe through WSL interop and a checkout '
                          'on a Windows drive')

CALLS = {
    'headless': 'doors -Seed 2 -Size 13 -Headless -DryRun',
    'list': 'doors -Seed [1, 3] -DryRun',
    'draw': 'doors -Seed 1 -Draw boxels -DryRun',
    'drawn': 'doors -DryRun',
}


@pytest.fixture(scope='module')
def out():
    win = subprocess.run(['wslpath', '-w', str(RUN_PS1)], capture_output=True,
                         text=True, check=True).stdout.strip()
    script = '; '.join(
        f"$global:LASTEXITCODE = 0; & '{win}' {args} *>&1 | Out-String; "
        f"\"exit=$LASTEXITCODE\"; '@@{name}'"
        for name, args in CALLS.items())
    proc = subprocess.run([_PWSH, '-NoProfile', '-NonInteractive', '-Command', script],
                          capture_output=True, text=True, timeout=300, cwd=str(ROOT))
    assert proc.returncode == 0, proc.stderr
    parts = re.split(r'@@(\w+)', proc.stdout)      # text, name, text, name ...
    return {name: parts[i] for i, name in zip(range(0, len(parts) - 1, 2), parts[1::2])}


def _commands(text):
    return [ln.strip() for ln in text.splitlines() if 'show_doors.py' in ln]


def _own(cmd):
    """The run's own command inside `...; exec flock $L bash -c '<it>'`."""
    m = re.search(r"; exec flock \$L bash -c '(.*)'$", cmd)
    return m.group(1).replace("'\\''", "'") if m else cmd


@needs_pwsh
def test_a_headless_run_names_this_checkout_its_size_and_state(out):
    (cmd,) = _commands(out['headless'])
    assert cmd.startswith('export SB_RUN=1; ') and 'exec flock $L bash -c' in cmd, cmd
    assert _own(cmd) == (f'cd {ROOT} && PYTHONHASHSEED=0 /root/armO-venvA/bin/python '
                         'doors/show_doors.py --size 13 --state 2 --vis 0'), cmd
    assert 'exit=0' in out['headless']


@needs_pwsh
def test_a_state_list_gives_one_window_command_per_state(out):
    cmds = _commands(out['list'])
    assert len(cmds) == 2, out['list']
    for state, cmd in zip((1, 3), cmds):
        assert _own(cmd).endswith(f'doors/show_doors.py --size 05 --state {state} --vis 1'), cmd


@needs_pwsh
def test_draw_is_dropped_with_the_doors_note(out):
    assert len(_commands(out['draw'])) == 1, out['draw']
    assert '--draw' not in out['draw'], out['draw']
    assert 'run doors draws what the robot knows' in out['draw'], out['draw']


@needs_pwsh
def test_no_seed_draws_a_state_of_lw1s(out):
    m = re.search(r'run: seed (\d+), drawn at random', out['drawn'])
    assert m and 1 <= int(m.group(1)) <= 10, out['drawn']
    (cmd,) = _commands(out['drawn'])
    assert f'--state {m.group(1)} --vis 1' in cmd, cmd


@pytest.mark.skipif(not sys.platform.startswith('linux') or shutil.which('bash') is None,
                    reason='run.sh is a bash script')
def test_run_sh_builds_the_same_command(tmp_path):
    res = subprocess.run(['bash', str(ROOT / 'run.sh'), 'doors', '--seed', '2', '--size', '7',
                          '--headless', '--dry-run'],
                         capture_output=True, text=True, timeout=60,
                         env={'PATH': '/usr/bin:/bin', 'HOME': str(tmp_path),
                              'SB_PYTHON': '/opt/py/bin/python',
                              'SB_LOCK': str(tmp_path / 'lock')})
    assert res.returncode == 0, res.stderr
    (line,) = [ln for ln in res.stdout.splitlines() if 'show_doors.py' in ln]
    assert line.endswith(f"cd {ROOT} && PYTHONHASHSEED=0 /opt/py/bin/python "
                         "doors/show_doors.py --size 07 --state 2 --vis 0'"), line
