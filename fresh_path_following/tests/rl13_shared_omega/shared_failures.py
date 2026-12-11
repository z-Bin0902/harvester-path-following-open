"""Preserve the original solver exception if the MPC wrapper returns no trace."""
import re
import zlib
from pathlib import Path
from shared_plan import digest, read, record_solver_failure, save


def stored_exception(path):
    # MATLAB serializes scalar strings in its v7.3 MAT file as UTF-16LE.
    # Inspect the original file and compressed records, accepting only an explicit
    # solver identifier AND its nonconvergence message with a numerical time.
    blob=path.read_bytes()
    def chunks():
        yield blob
        for m in re.finditer(rb'\x78[\x01\x5e\x9c\xda]',blob):
            try:yield zlib.decompress(blob[m.start():])
            except zlib.error:continue
    identifier='Simulink:Solver:Error'
    found=False;text=None
    pattern=r'Nonlinear iteration is not converging[^\x00\r\n]*?at time\s+[0-9.eE+\-]+[^\x00\r\n]*'
    for chunk in chunks():
        found |= identifier.encode('utf-16le') in chunk
        for off in (0,1):
            s=chunk[off:].decode('utf-16le',errors='replace')
            m=re.search(pattern,s)
            if m:text=m.group(0)
        if found and text:return dict(identifier=identifier,error=text)
    return None


def resolved(j,reply):
    if record_solver_failure(j,reply):return True
    if reply.get('identifier')!='PFCS:Omega:NoTrajectory' or 'SIMULATION_EXCEPTION' not in reply.get('error',''):return False
    f=Path(j['directory']);source=f/'failed_native.mat'
    if not source.is_file():return False
    native=stored_exception(source)
    if not native or not record_solver_failure(j,native):return False
    original=read(f/'result.json')
    original.update(original_wrapper_error=reply['error'],stored_native_sha256=digest(source))
    save(f/'result.json',original)
    return True
