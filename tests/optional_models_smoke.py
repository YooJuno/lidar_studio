#!/usr/bin/env python3
"""Exercise the private Windows runtime and original optional models on CPU."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import urllib.request

ROOT=Path(__file__).resolve().parents[1]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--native-dir',type=Path,required=True)
    args=parser.parse_args()
    if sys.platform!='win32':parser.error('Run on Windows x64')
    output=args.output.resolve();output.mkdir(parents=True,exist_ok=True)
    spec=json.loads((ROOT/'python/lidar_detection/runtime.json').read_text())['windows_x64']
    archive=output/'python.tar.gz'
    request=urllib.request.Request(spec['url'],headers={'User-Agent':'LiDAR-Studio-runtime-check'})
    with urllib.request.urlopen(request,timeout=120) as response,archive.open('wb') as file:
        while True:
            block=response.read(1024*1024)
            if not block:break
            file.write(block)
    digest=hashlib.sha256()
    with archive.open('rb') as file:
        for block in iter(lambda:file.read(1024*1024),b''):digest.update(block)
    if digest.hexdigest()!=spec['sha256']:raise RuntimeError('Runtime checksum mismatch')
    with tempfile.TemporaryDirectory(prefix='private-runtime-',dir=output) as temporary:
        subprocess.run(['tar.exe','-xzf',str(archive),'-C',temporary],check=True)
        python=Path(temporary)/'python/python.exe'
        env=dict(os.environ,XDG_CONFIG_HOME=str(output/'settings'),XDG_DATA_HOME=str(output/'data'),
                 LIDAR_VIEWER_NATIVE_DIR=str(args.native_dir.resolve()),PYTHONDONTWRITEBYTECODE='1')
        for index,(name,folder) in enumerate([('sigma','centerpoint-sigma-v4.1'),('short_range_v4','centerpoint-shortrange-v4.1')]):
            command=[str(python),'-E','-s','-B',str(ROOT/'tools/setup_detector.py'),
                     '--runtime-python',str(python),'--model',name]
            if index==0:command.append('--install-packages')
            subprocess.run(command,env=env,check=True)
            subprocess.run([str(python),'-E','-s','-B',str(ROOT/'tests/test_centerpoint.py'),
                '--require-native','--provider','cpu','--model',name,
                '--model-dir',str(output/'data/lidar_viewer/detector'/folder),
                '--cloud',str(ROOT/'third_party/patchwork_plusplus/data/000000.bin')],env=env,check=True)
    print('Windows private runtime, original Sigma and ShortRange v4.1 inference passed',flush=True)


if __name__=='__main__':main()
