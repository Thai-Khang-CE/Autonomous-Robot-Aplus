"""Python bindings for the optional, preloaded diagnostic library."""

import ctypes


class WaitSample(ctypes.Structure):
    _fields_ = [
        ("started_ns", ctypes.c_uint64),
        ("elapsed_ns", ctypes.c_uint64),
        ("mutex", ctypes.c_void_p),
        ("caller", ctypes.c_void_p),
        ("module", ctypes.c_char_p),
        ("symbol", ctypes.c_char_p),
        ("module_offset", ctypes.c_uint64),
        ("result", ctypes.c_int),
    ]

    def to_dict(self):
        record = {name: getattr(self, name) for name, _ in self._fields_}
        for name in ("module", "symbol"):
            if record[name]:
                record[name] = record[name].decode(errors="replace")
        return record


class NativeWaitProbe:
    def __init__(self):
        library = ctypes.PyDLL(None)
        self.begin = library.aplus_native_wait_begin
        self.begin.argtypes = []
        self.begin.restype = None
        self.end = library.aplus_native_wait_end
        self.end.argtypes = []
        self.end.restype = None
        self.lock_calls = library.aplus_native_wait_lock_calls
        self.count = library.aplus_native_wait_count
        self.dropped = library.aplus_native_wait_dropped
        for query in (self.lock_calls, self.count, self.dropped):
            query.argtypes = []
            query.restype = ctypes.c_uint
        self.read = library.aplus_native_wait_read
        self.read.argtypes = [ctypes.c_uint, ctypes.POINTER(WaitSample)]
        self.read.restype = ctypes.c_int

    def samples(self):
        result = []
        for index in range(self.count()):
            sample = WaitSample()
            if self.read(index, ctypes.byref(sample)) != 0:
                raise RuntimeError("could not read recorded wait")
            result.append(sample.to_dict())
        return result
