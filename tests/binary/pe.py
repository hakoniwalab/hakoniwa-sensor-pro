"""Read Windows x64 binaries (PE/COFF): what a DLL imports and exports, what a static library leaves undefined.

Only Python is needed, so the checks and the build use the same reader without a compiler's own tools.
"""
import struct
from pathlib import Path

X64 = 0x8664


def _text(data, at):
    return data[at:data.index(b"\0", at)].decode()


def _image(path):
    """(data, file offset of an RVA, data directories) of a DLL."""
    data = Path(path).read_bytes()
    pe = struct.unpack_from("<I", data, 0x3C)[0]
    if data[:2] != b"MZ" or data[pe:pe + 4] != b"PE\0\0":
        raise ValueError(f"{path} is not a Windows DLL")
    machine, sections = struct.unpack_from("<HH", data, pe + 4)
    optional_size = struct.unpack_from("<H", data, pe + 20)[0]
    optional = pe + 24
    if machine != X64 or struct.unpack_from("<H", data, optional)[0] != 0x20B:
        raise ValueError(f"{path} is not an x64 DLL")
    table = [struct.unpack_from("<IIII", data, optional + optional_size + 40 * i + 8) for i in range(sections)]

    def offset(rva):
        for virtual_size, address, raw_size, raw in table:
            if address <= rva < address + max(virtual_size, raw_size):
                return rva - address + raw
        raise ValueError(f"{path}: no section has the address {rva:#x}")

    count = struct.unpack_from("<I", data, optional + 108)[0]
    directories = [struct.unpack_from("<II", data, optional + 112 + 8 * i) for i in range(count)]
    return data, offset, directories


def imports(dll):
    """The names of the DLLs that a DLL needs, those loaded on first use included."""
    data, offset, directories = _image(dll)
    names = []
    for index, size, name_field in ((1, 20, 12), (13, 32, 4)):  # import table, delay-load import table
        if index >= len(directories) or not directories[index][0]:
            continue
        at = offset(directories[index][0])
        while True:
            name = struct.unpack_from("<I", data, at + name_field)[0]
            if not name:
                break
            names.append(_text(data, offset(name)))
            at += size
    return names


def exports(dll):
    """The names that a DLL shows."""
    data, offset, directories = _image(dll)
    if not directories or not directories[0][0]:
        return set()
    at = offset(directories[0][0])
    count = struct.unpack_from("<I", data, at + 24)[0]
    names = offset(struct.unpack_from("<I", data, at + 32)[0]) if count else 0
    return {_text(data, offset(struct.unpack_from("<I", data, names + 4 * i)[0])) for i in range(count)}


def _undefined_in_object(data, where):
    machine, sections = struct.unpack_from("<HH", data, 0)
    if machine == 0 and sections == 0xFFFF:  # the format of /bigobj
        machine = struct.unpack_from("<H", data, 6)[0]
        symbols, count = struct.unpack_from("<II", data, 48)
        size, layout = 20, "<IiHBB"
    else:
        symbols, count = struct.unpack_from("<II", data, 8)
        size, layout = 18, "<IhHBB"
    if machine != X64:
        raise ValueError(f"{where}: not an x64 object ({machine:#x})")
    strings = symbols + count * size
    index = 0
    while index < count:
        at = symbols + index * size
        value, section, _, kind, extra = struct.unpack_from(layout, data, at + 8)
        index += 1 + extra
        if kind not in (2, 105) or section != 0 or value:  # external or weak external, not defined here
            continue
        if data[at:at + 4] == b"\0\0\0\0":
            yield _text(data, strings + struct.unpack_from("<I", data, at + 4)[0])
        else:
            yield data[at:at + 8].rstrip(b"\0").decode()


def undefined_symbols(library):
    """The names that the objects of a static library use and do not define themselves."""
    data = Path(library).read_bytes()
    if data[:8] != b"!<arch>\n":
        raise ValueError(f"{library} is not a static library")
    names, at, objects = set(), 8, 0
    while at + 60 <= len(data):
        member = data[at:at + 16].decode().rstrip()
        size = int(data[at + 48:at + 58])
        if member not in ("/", "//", "/SYM64/", "/<ECSYMBOLS>/"):
            names.update(_undefined_in_object(data[at + 60:at + 60 + size], f"{library} ({member})"))
            objects += 1
        at += 60 + size + size % 2
    if not objects:
        raise ValueError(f"{library} has no objects")
    return names
