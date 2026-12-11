"""Small read-only MAT v5/v7 reader for saved numeric diagnostic structures.

Uses only Python's standard library and NumPy. MATLAB opaque objects are
reported as opaque metadata; they are not executed or reconstructed.
"""

from __future__ import annotations

import struct
import zlib
from pathlib import Path

import numpy as np


class MatV5Reader:
    def __init__(self, data: bytes):
        if len(data) < 128 or data[126:128] not in (b"IM", b"MI"):
            raise ValueError("Expected a MAT v5/v7 file, not v7.3/HDF5")
        self.endian = "<" if data[126:128] == b"IM" else ">"
        self.data = data

    def element(self, buf: bytes, pos: int):
        first = struct.unpack_from(self.endian + "I", buf, pos)[0]
        small_size = first >> 16
        if small_size:
            if small_size > 4:
                raise ValueError("Invalid small-data element")
            return first & 65535, buf[pos + 4 : pos + 4 + small_size], pos + 8
        typ, size = struct.unpack_from(self.endian + "II", buf, pos)
        start = pos + 8
        if start + size > len(buf):
            raise ValueError("MAT data element exceeds its container")
        # miCOMPRESSED elements emitted by MATLAB need not be padded.
        return typ, buf[start : start + size], start + size + (0 if typ == 15 else (-size) % 8)

    def numeric(self, typ: int, payload: bytes):
        dtypes = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 9: "f8", 12: "i8", 13: "u8"}
        if typ not in dtypes:
            raise ValueError(f"Unsupported numeric MAT type {typ}")
        return np.frombuffer(payload, dtype=self.endian + dtypes[typ]).copy()

    def matrix(self, buf: bytes):
        if not buf:
            return "", np.empty((0, 0))
        pos = 0
        _, flags_raw, pos = self.element(buf, pos)
        flags = struct.unpack_from(self.endian + "I", flags_raw)[0]
        cls = flags & 255
        if cls == 17:
            return "", {"__matlab_opaque__": True, "byte_count": len(buf)}
        _, dims_raw, pos = self.element(buf, pos)
        shape = tuple(int(v) for v in np.frombuffer(dims_raw, dtype=self.endian + "i4"))
        _, name_raw, pos = self.element(buf, pos)
        name = name_raw.decode("utf-8", errors="replace")
        count = int(np.prod(shape))
        if cls == 2:
            _, length_raw, pos = self.element(buf, pos)
            field_length = struct.unpack_from(self.endian + "i", length_raw)[0]
            _, names_raw, pos = self.element(buf, pos)
            names = [names_raw[k : k + field_length].split(b"\0")[0].decode("utf-8") for k in range(0, len(names_raw), field_length)]
            structs = []
            for _ in range(count):
                item = {}
                for field in names:
                    typ, payload, pos = self.element(buf, pos)
                    if typ != 14:
                        raise ValueError(f"Expected matrix for struct field {field}")
                    item[field] = self.matrix(payload)[1]
                structs.append(item)
            if count == 1:
                return name, structs[0]
            result = np.empty(count, dtype=object)
            result[:] = structs
            return name, result.reshape(shape, order="F")
        if cls == 1:
            cells = np.empty(count, dtype=object)
            for k in range(count):
                typ, payload, pos = self.element(buf, pos)
                if typ != 14:
                    raise ValueError("Expected matrix within cell array")
                cells[k] = self.matrix(payload)[1]
            return name, cells.reshape(shape, order="F")
        if cls not in (4, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15):
            return name, {"__unsupported_matlab_class__": cls, "shape": shape, "byte_count": len(buf)}
        if pos >= len(buf):
            return name, np.empty(shape)
        typ, payload, pos = self.element(buf, pos)
        if cls == 4:
            if typ == 16:
                return name, payload.decode("utf-8")
            if typ in (4, 17):
                return name, payload.decode("utf-16-le" if self.endian == "<" else "utf-16-be")
            if typ == 18:
                return name, payload.decode("utf-32-le" if self.endian == "<" else "utf-32-be")
            return name, payload.decode("latin-1")
        value = self.numeric(typ, payload)
        if flags & 0x0800:
            imag_typ, imag_raw, pos = self.element(buf, pos)
            value = value + 1j * self.numeric(imag_typ, imag_raw)
        if flags & 0x0200:
            value = value.astype(bool)
        return name, value.reshape(shape, order="F")

    def stream(self, buf: bytes):
        result = {}
        pos = 0
        while pos + 8 <= len(buf):
            typ, payload, pos = self.element(buf, pos)
            if typ == 15:
                result.update(self.stream(zlib.decompress(payload)))
            elif typ == 14:
                name, value = self.matrix(payload)
                if name:
                    result[name] = value
            else:
                raise ValueError(f"Unexpected top-level MAT type {typ}")
        return result

    def read(self):
        return self.stream(self.data[128:])


def loadmat(path):
    return MatV5Reader(Path(path).read_bytes()).read()
