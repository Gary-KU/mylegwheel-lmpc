"""Run checks with an absolute, installed Windows compiler path."""
from pathlib import Path
import os
import runpy
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
os.chdir(ROOT)
GCC=Path('D:/app/clion/clion+stm32/x86_64-8.1.0-release-posix-sjlj-rt_v6-rev0/mingw64/bin/gcc.exe')
original_run=subprocess.run
def run(command,*args,**kwargs):
    if isinstance(command,list) and command and command[0]=='gcc':
        command=[str(GCC),*command[1:]]
    return original_run(command,*args,**kwargs)
subprocess.run=run
for name in sys.argv[1:]:
    print(f'CHECK {name}',flush=True)
    runpy.run_path(str(ROOT/name),run_name='__main__')
