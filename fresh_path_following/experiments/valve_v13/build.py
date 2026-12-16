"""Compile against the repository force/contact equations, omitting the two speed servos."""
from pathlib import Path
import os,subprocess
H=Path(__file__).resolve().parent
P=Path(os.getenv('P',H.parents[1]))
D=H/'build';D.mkdir(exist_ok=True)
track=(P/'src/+dualtrack/advance.cpp').read_text()
wheel=(P/'src/+wheeled/wheel18.cpp').read_text()
def code(s,mark,end):
    return s[s.index(mark):s.index(end)]
# Copy just the chassis derivative bodies. Actuators implemented in hydraulic.hpp.
a=code(track,'using State=', 'void vectorArg')
a=a[:a.index('        const double scale=side')] + '''
        ds[8+side]=0.;
        ds[6+side]=(s[8+side]-reaction-55.*s[6+side])/p.beltMass;
''' +a[a.index('        if(log){(*log)[side]'):]
a=a.replace('(*log)[8]=command[0];(*log)[9]=command[1];','').replace('const double* command,','')
assert 'command' not in a and 'forceSet' not in a
b=code(wheel,'using State =','template<size_t N> mxArray*')
(D/'chassis.hpp').write_text('#pragma once\nnamespace tracked {\n'+a+'\n}\nnamespace wheels {\n'+b+'\n}\n')
subprocess.run([os.environ.get('CXX','clang++'),'-std=c++17','-O3','-Wall','-Wextra','-I'+str(D),str(H/'main.cpp'),'-o',str(D/'simulate')],check=True)
