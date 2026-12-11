#!/usr/bin/env python3
"""Build a power-policy firmware profile with the local ESP-IDF environment."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--profile', choices=('mpu', 'stock', 'bno', 'production'), default='mpu')
    ap.add_argument('--build-dir')
    args = ap.parse_args()
    root = Path(__file__).resolve().parents[2]
    activate = Path.home()/'.espressif/tools/activate_idf_v6.0.1.sh'
    env = os.environ.copy()
    for line in subprocess.check_output(['bash', str(activate), '-e'], text=True).splitlines():
        if '=' in line:
            k, v = line.split('=', 1)
            env[k] = v
    defaults = ['sdkconfig.defaults']
    if args.profile == 'production':
        defaults.append('sdkconfig.production')
    elif args.profile != 'stock':
        defaults.append('sdkconfig.fusion')
    if args.profile == 'mpu':
        defaults.append('tools/power/sdkconfig.mpu')
    build = args.build_dir or ('build-power' if args.profile == 'mpu' else 'build-power-'+args.profile)
    flavor = 'production' if args.profile == 'production' else 'power'
    cmd = [env['IDF_PYTHON_ENV_PATH']+'/bin/python', env['IDF_PATH']+'/tools/idf.py',
           '-B', build, '-D', 'SDKCONFIG='+build+'/sdkconfig',
           '-D', 'SDKCONFIG_DEFAULTS='+';'.join(defaults),
           '-D', 'STREAM_APP_VERSION_FLAVOR='+flavor, 'reconfigure', 'build']
    result = subprocess.call(cmd, cwd=root, env=env)
    if result == 0:
        names = subprocess.check_output(['git', 'ls-files', '--cached', '--others', '--exclude-standard',
                 'main', 'components', 'freertos', 'CMakeLists.txt', 'sdkconfig.defaults',
                 'sdkconfig.fusion', 'sdkconfig.production', 'Makefile', 'dependencies.lock',
                 'tools/power'], cwd=root, text=True).splitlines()
        source = {name: hashlib.sha256((root/name).read_bytes()).hexdigest()
                  for name in names if (root/name).is_file()}
        output = root/build
        manifest = {'profile': args.profile, 'flavor': flavor, 'sources': source,
                    'sdkconfig_sha256': hashlib.sha256((output/'sdkconfig').read_bytes()).hexdigest(),
                    'binary_sha256': hashlib.sha256((output/'esp32_wifi_stream.bin').read_bytes()).hexdigest(),
                    'elf_sha256': hashlib.sha256((output/'esp32_wifi_stream.elf').read_bytes()).hexdigest()}
        (output/'power-build.json').write_text(json.dumps(manifest, indent=2))
    return result


if __name__ == '__main__':
    raise SystemExit(main())
