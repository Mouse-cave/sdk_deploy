#!/usr/bin/env python3
"""Paired, clean native ARM64 measurements. Never edits either input checkout."""
import argparse
import difflib
import hashlib
import json
import os
from pathlib import Path
import platform
import shlex
import shutil
from statistics import median
import subprocess
import sys
import tempfile
import time

CHECKS = Path(__file__).resolve().parent
SDK = Path('src/S10_sdk_deploy')
ONBOARD = SDK / 'onboard'
DEVICE = Path('build/s10_onboard')
APP = Path('lib/s10_sdk_deploy/rl_deploy')
ORIGINAL = ['colcon', 'build', '--packages-up-to', 's10_sdk_deploy',
            '--cmake-args', '-DBUILD_PLATFORM=arm']
EDITS = {
    'original': ('s10_policy_runner.hpp', ('Vec4f(80, 80,', 'Vec4f(81, 80,'),
                 ('Vec4f(2, 2,', 'Vec4f(2.1, 2,')),
    'device': ('s10_gains.cpp', ('{80.f, 80.f,', '{81.f, 80.f,'),
               ('{2.f, 2.f,', '{2.1f, 2.f,')),
}


def sha(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()


def stage(source, destination):
    def copy_file(src, dst):
        # Third-party headers, models and assets are immutable SDK inputs.
        # Share only those, and only when the filesystem supports hard links.
        if set(Path(src).parts) & {'third_party', 'policy', 'S10_description'}:
            try:
                os.link(src, dst)
                return dst
            except OSError:
                pass
        return shutil.copy2(src, dst)

    for package in (SDK, Path('src/drdds')):
        shutil.copytree(source / package, destination / package,
                        symlinks=True, copy_function=copy_file,
                        ignore=shutil.ignore_patterns('.git', 'build', 'install', 'log', '__pycache__'))


def execute(root, cmd, log):
    with log.open('wb') as stream:
        stream.write(('$ ' + shlex.join(str(arg) for arg in cmd) + '\n').encode())
        stream.flush()
        start = time.monotonic_ns()
        result = subprocess.run(cmd, cwd=root, stdout=stream, stderr=subprocess.STDOUT)
        elapsed = (time.monotonic_ns() - start) / 1e9
    if result.returncode:
        raise RuntimeError(f'{cmd[0]} failed ({result.returncode}), see {log}')
    return round(elapsed, 6)


def check_policy(root, kind, results, name):
    sdk = root / SDK
    ort = sdk / 'third_party/onnxruntime/arm'
    options = ['aarch64-linux-gnu-g++', '-O3', '-DNDEBUG', '-std=gnu++17', '-fPIC', '-w']
    for folder in ['include/types', 'include/utils', 'run_policy', 'third_party/eigen']:
        options += ['-I', sdk / folder]
    if kind == 'device':
        options += ['-DS10_LINK_CORE', root / DEVICE / 'core/policy.o', root / (name + '-gains.o')]
    cmd = options + ['-I', ort / 'include', CHECKS / 'policy.cpp', '-o', root / 'check-policy',
                     '-L', ort / 'lib', '-lonnxruntime', '-Wl,-rpath,' + str(ort / 'lib'), '-lpthread']
    execute(root, cmd, results / (name + '-compile.log'))
    execute(root, ['./check-policy', sdk / 'policy/policy.onnx', results / (name + '.bin')],
            results / (name + '-run.log'))


def trial(root, kind, cmd, folder, verify):
    out = folder / kind
    out.mkdir()
    filename, *changes = EDITS[kind]
    path = root / SDK / 'run_policy' / filename
    if path.is_symlink():
        raise ValueError('Expected a regular gain definition')
    default = altered = path.read_text()
    for old, new in changes:
        if altered.count(old) != 1:
            raise ValueError(f'Expected exactly one occurrence of {old} in {filename}')
        altered = altered.replace(old, new)
    diff = difflib.unified_diff(default.splitlines(True), altered.splitlines(True),
                                fromfile=filename, tofile=filename)
    (out / 'edit.diff').write_text(''.join(diff))
    app = root / 'install' / ('s10_onboard' if kind == 'device' else 's10_sdk_deploy') / APP
    assert not (root / 'build').exists() and not (root / 'install').exists()
    data = {}
    for label, text in [('clean', None), ('edit', altered), ('restore', default)]:
        if text is not None:
            path.write_text(text)
        before = {p: p.stat().st_mtime_ns for p in (root / 'build').rglob('*.o')}
        elapsed = execute(root, cmd, out / (label + '.log'))
        touched = sorted(str(p.relative_to(root)) for p in (root / 'build').rglob('*.o')
                         if before.get(p) != p.stat().st_mtime_ns)
        digest = sha(app)
        if kind == 'device':
            assert digest == sha(root / DEVICE / 'middleware/rl_deploy')
            if text is not None:
                assert touched == ['build/s10_onboard/core/gains.o'], touched
        else:
            source = root / 'log/latest_build'
            for package in ('drdds', 's10_sdk_deploy'):
                shutil.copyfile(source / package / 'streams.log', out / f'{label}-{package}.log')
        data[label] = dict(seconds=elapsed, rebuilt=touched, installed_sha256=digest)
        print(folder.name, kind, label, f'{elapsed:.3f}s', len(touched), 'objects', flush=True)
        if verify and kind == 'device':
            shutil.copyfile(root / DEVICE / 'core/gains.o', root / (label + '-gains.o'))
    if verify:
        # Keep additional probe compilation and inference out of the measurements.
        for label, text in [('clean', default), ('edit', altered), ('restore', default)]:
            if kind == 'original':
                path.write_text(text)
            check_policy(root, kind, out, label)
    assert data['clean']['installed_sha256'] != data['edit']['installed_sha256']
    assert data['restore']['installed_sha256'] == data['clean']['installed_sha256']
    return data


def verify_flags(original, device, folder):
    def flags(root, target):
        path = root / 'CMakeFiles' / (target + '.dir') / 'flags.make'
        return next(shlex.split(s.split('=', 1)[1]) for s in path.read_text().splitlines()
                    if s.startswith(('CXX_FLAGS =', 'C_FLAGS =')))

    middle = device / DEVICE / 'middleware'
    sdk_flags = flags(original / 'build/s10_sdk_deploy', 'rl_deploy')
    assert flags(middle, 'transport_core') == sdk_flags
    cxx = Path(shutil.which('aarch64-linux-gnu-g++')).resolve()
    assert cxx.samefile(shutil.which('c++'))
    commands = [shlex.split(s) for s in (folder / 'device/clean.log').read_text().splitlines()
                if s.startswith('aarch64-linux-gnu-g++ ')]
    assert len(commands) == 4
    for cmd in commands:
        assert cmd[1:1 + len(sdk_flags)] == sdk_flags
    checks = {'compiler': cxx.name, 'SDK': sdk_flags}
    for suffix in ('generator_c', 'typesupport_c', 'typesupport_introspection_c',
                   'typesupport_fastrtps_c'):
        target = 'drdds__rosidl_' + suffix
        config = flags(original / 'build/drdds', target)
        assert flags(middle / 'drdds', target) == config
        checks[target] = config
    (folder / 'flags.json').write_text(json.dumps(checks, indent=2) + '\n')


def verify_results(original, device, folder, jobs):
    verify_flags(original, device, folder)
    # Compare the generated files (including the 20 messages and one service).
    a = original / 'build/drdds'
    b = device / DEVICE / 'middleware/drdds'
    counts = {}
    for kind in ('generator_c', 'typesupport_c', 'typesupport_introspection_c',
                 'typesupport_fastrtps_c', 'generator_type_description'):
        def snapshot(directory):
            return {str(p.relative_to(directory)): sha(p)
                    for p in (directory / ('rosidl_' + kind)).rglob('*') if p.is_file()}
        source, candidate = snapshot(a), snapshot(b)
        assert source and source == candidate, (kind, [n for n in source if source[n] != candidate.get(n)])
        counts[kind] = len(source)
    assert len(list((device / 'install/s10_onboard/share/drdds').rglob('*.idl'))) == 21
    (folder / 'generated-files.json').write_text(json.dumps(counts, indent=2) + '\n')
    command = [sys.executable, CHECKS / 'policy.py', folder / 'original/clean.bin',
               folder / 'original/edit.bin'] + [folder / 'device' / (step + '.bin')
                                                 for step in ('clean', 'edit', 'restore')]
    execute(device, command, folder / 'policy.log')
    if set(os.listdir('/sys/class/net')) == {'lo'}:
        execute(device, ['cmake', '--build', DEVICE / 'middleware', '--target',
                         's10_loopback', '--parallel', str(jobs)], folder / 'peer-compile.log')
        execute(device, ['bash', '-ec', 'source "$1"; exec python3 "$2" "$3"', 'loopback',
                         original / 'install/setup.bash', CHECKS / 'loopback.py', device],
                folder / 'loopback.log')
    else:
        print('Skipped loopback test: use a disconnected network namespace with lo only.')
    print('Matched generated files', counts, flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('pristine', type=Path, help='root of a separate, pristine checkout')
    p.add_argument('results', type=Path, help='new directory for evidence')
    p.add_argument('--pairs', type=int, default=3)
    p.add_argument('--jobs', type=int, default=4)
    args = p.parse_args()
    if not __debug__ or args.jobs < 1 or args.pairs < 1:
        p.error('Use positive job/pair counts and Python without -O')
    if platform.machine() != 'aarch64' or os.getenv('ROS_DISTRO') != 'jazzy':
        p.error('Use native ARM64 with a clean ROS 2 Jazzy shell')
    if os.environ.get('DESTDIR'):
        p.error('Start in a clean shell without DESTDIR')
    sources = {'original': args.pristine.resolve(), 'device': CHECKS.parents[3]}
    if sources['original'] == sources['device']:
        p.error('Need separate original and candidate trees')
    out = args.results.resolve()
    if any(out.is_relative_to(root / 'src') for root in sources.values()):
        p.error('Choose a results directory outside the source trees')
    out.mkdir(parents=True, exist_ok=False)
    os.environ.update(PYTHONHASHSEED='0', MAKEFLAGS=f'-j{args.jobs}',
                      CMAKE_BUILD_PARALLEL_LEVEL=str(args.jobs), CCACHE_DISABLE='1')
    commands = {'original': ORIGINAL,
                'device': ['make', f'-j{args.jobs}', '-f', str(ONBOARD / 'Makefile')]}
    report = {'jobs': args.jobs, 'commands': commands, 'arch': platform.machine(),
              'ros': os.environ['ROS_DISTRO'], 'pairs': []}
    for exe in ('aarch64-linux-gnu-g++', 'cmake', 'make'):
        report[exe] = subprocess.check_output([exe, '--version'], text=True).splitlines()[0]
    for i in range(args.pairs):
        folder = out / f'pair-{i + 1}'
        folder.mkdir()
        order = ['original', 'device'] if i % 2 == 0 else ['device', 'original']
        data = {'order': order}
        with tempfile.TemporaryDirectory(prefix='s10-') as tmp:
            trees = {k: Path(tmp) / k for k in order}
            for k in order:
                stage(sources[k], trees[k])
            for k in order:
                data[k] = trial(trees[k], k, commands[k], folder, i == args.pairs - 1)
            for label in ('clean', 'edit'):
                ratio = data['device'][label]['seconds'] / data['original'][label]['seconds']
                data[label + '_ratio'] = round(ratio, 7)
            report['pairs'].append(data)
            (out / 'measurements.json').write_text(json.dumps(report, indent=2) + '\n')
            if i == args.pairs - 1:
                verify_results(trees['original'], trees['device'], folder, args.jobs)
    for label in ('clean', 'edit'):
        r = [pair[label + '_ratio'] for pair in report['pairs']]
        print(label, 'median ratio', f'{median(r):.3%}', 'range', f'{min(r):.3%} to {max(r):.3%}')


if __name__ == '__main__':
    main()
