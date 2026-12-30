#!/usr/bin/env python3
"""Run each test module in a fresh process to isolate root/Pi module names."""
from pathlib import Path
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]
TESTS = ROOT / 'tests'


def main():
    failures = []
    total = 0
    files = sorted(TESTS.glob('test_*.py'))
    for path in files:
        result = subprocess.run(
            [sys.executable, '-m', 'unittest', 'discover', '-s', str(TESTS), '-p', path.name],
            cwd=ROOT, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        lines = result.stdout.splitlines()
        summary = next((line for line in reversed(lines)
                        if line.startswith(('Ran ', 'FAILED', 'OK (')) or line == 'OK'),
                       'No test summary')
        print(f'{path.name}: {summary}', flush=True)
        for line in lines:
            if line.startswith('Ran '):
                total += int(line.split()[1])
        if result.returncode:
            failures.append((path.name, result.stdout))
    print(f'{len(files)} test files, {total} tests, {len(failures)} failed files')
    for name, output in failures:
        print(f'\n--- {name} ---\n{output}')
    return bool(failures)


if __name__ == '__main__':
    raise SystemExit(main())
