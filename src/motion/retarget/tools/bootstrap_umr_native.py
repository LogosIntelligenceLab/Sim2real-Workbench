#!/usr/bin/env python3
"""Build pinned Clarabel C ABI; no Rust or Python interpreter is used at runtime."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import tarfile
import urllib.request

ROOT=Path(__file__).resolve().parents[4]
CPP='0de6259a3edfd5cc041ec42b2148599ce63e73cb'
RS='25540f559592068d0c8a80e46ded1b21760212a1'
RUST='1.90.0'


def fetch_tar(url,folder):
    folder.mkdir(parents=True,exist_ok=True)
    archive=folder/'source.tar'
    urllib.request.urlretrieve(url,archive)
    with tarfile.open(archive) as tar:
        for member in tar.getmembers():
            path=(folder/member.name).resolve()
            if not path.is_relative_to(folder.resolve()):raise ValueError('Unsafe archive path')
        tar.extractall(folder)
    archive.unlink()
    return next(p for p in folder.iterdir() if p.is_dir())


def main():
    p=argparse.ArgumentParser(__doc__);p.add_argument('--work',type=Path,default=ROOT/'out/umr-native-deps');a=p.parse_args();a.work=a.work.resolve()
    arch=platform.machine()
    if arch not in ['aarch64','x86_64']:p.error('Unsupported native architecture: '+arch)
    source=a.work/'clarabel-cpp'
    if not source.exists():
        temp=fetch_tar('https://api.github.com/repos/oxfordcontrol/Clarabel.cpp/tarball/'+CPP,a.work/'download-cpp');temp.rename(source)
        rs=source/'Clarabel.rs'
        if rs.exists():rs.rmdir()
        temp=fetch_tar('https://api.github.com/repos/oxfordcontrol/Clarabel.rs/tarball/'+RS,a.work/'download-rs');temp.rename(rs)
    env=dict(os.environ)
    if not shutil.which('cargo'):
        prefix=a.work/'rust'
        if not (prefix/'bin/cargo').exists():
            for component in ['rustc','rust-std','cargo']:
                name=f'{component}-{RUST}-{arch}-unknown-linux-gnu.tar.xz'
                url='https://static.rust-lang.org/dist/'+name
                archive=a.work/name;urllib.request.urlretrieve(url,archive)
                expected=urllib.request.urlopen(url+'.sha256').read().decode().split()[0]
                if hashlib.sha256(archive.read_bytes()).hexdigest()!=expected:raise ValueError('Rust download checksum mismatch')
                folder=a.work/'rust-download';folder.mkdir(exist_ok=True)
                with tarfile.open(archive) as tar:tar.extractall(folder)
                subprocess.run(['bash',str(folder/name.removesuffix('.tar.xz')/'install.sh'),'--prefix='+str(prefix),'--disable-ldconfig'],check=True)
                archive.unlink()
        env['PATH']=str(prefix/'bin')+os.pathsep+env['PATH']
    env['PATH']=str(Path.home()/'.cargo/bin')+os.pathsep+env['PATH']
    build=a.work/'build'
    subprocess.run(['cmake','-S',str(source),'-B',str(build),'-DCMAKE_BUILD_TYPE=Release'],check=True,env=env)
    subprocess.run(['cmake','--build',str(build),'--target','libclarabel_c','-j4'],check=True,env=env)
    dest=ROOT/'src/motion/retarget/vendor/clarabel/lib'/arch;dest.mkdir(parents=True,exist_ok=True)
    lib=source/'rust_wrapper/target/release/libclarabel_c.so'
    shutil.copy2(lib,dest/lib.name)
    print(json.dumps({'library':str(dest/lib.name),'sha256':hashlib.sha256(lib.read_bytes()).hexdigest(),'cpp_commit':CPP,'rs_commit':RS},indent=2))

if __name__=='__main__':main()
