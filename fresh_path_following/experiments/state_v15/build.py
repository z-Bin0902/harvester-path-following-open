"""Compile the high-level policy without including (or linking against) a specific plant at compile time."""
from pathlib import Path
import subprocess, os
H=Path(__file__).resolve().parent
P=Path(os.environ.get('P',H.parents[1]))
D=H/'build'
D.mkdir(exist_ok=True)
def fragment(path,first,last):
    s=(P/path).read_text()
    return s[s.index(first):s.index(last)]
a=fragment('src/+dualtrack/advance.cpp','using State=', 'void vectorArg')
b=fragment('src/+wheeled/wheel18.cpp','using State =','template<size_t N> mxArray*')
(D/'chassis.hpp').write_text('#pragma once\nnamespace tracked {\n'+a+'\n}\nnamespace wheels {\n'+b+'\n}\n')
cxx=[os.environ.get('CXX','clang++'),'-std=c++17','-Wall','-Wextra','-O3']
subprocess.run(cxx+['-c','core.cpp','-o','build/core.o'],cwd=H,check=True)
subprocess.run(cxx+['-Ibuild','sim.cpp','replan.cpp','build/core.o','-o','build/sim'],cwd=H,check=True)
