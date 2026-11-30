"""Local test launcher: isolate MinGW DLL lookup without modifying the installed toolchain."""
from pathlib import Path
import runpy
import subprocess
import sys

runner = Path(__file__).resolve()
compiler_dir = runner.parent / 'vision_shoot_host_gcc'
original_run = subprocess.run

def run(args, *positional, **kwargs):
    if isinstance(args, (list, tuple)) and args:
        name = Path(str(args[0])).name.lower()
        if name in ('gcc', 'gcc.exe'):
            args = ['D:/mingw64/bin/gcc.exe', '-B' + compiler_dir.as_posix() + '/', '-fno-use-linker-plugin', *args[1:]]
        elif name.startswith('python') and len(args) > 1 and str(args[1]).endswith('.py'):
            args = [args[0], str(runner), *args[1:]]
    return original_run(args, *positional, **kwargs)

subprocess.run = run
script = sys.argv[1]
sys.argv = sys.argv[1:]
runpy.run_path(script, run_name='__main__')
