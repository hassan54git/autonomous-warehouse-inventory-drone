import vl53l5cx_ctypes, pathlib, sys
p = pathlib.Path(vl53l5cx_ctypes.__file__)
s = p.read_text()
if "PATCHED_64BIT" in s:
    sys.exit(f"Already patched: {p}")
s = s.replace("from ctypes import CDLL,", "from ctypes import c_void_p, CDLL,", 1)
s = s.replace('_VL53 = CDLL(_PATH / _NAME)\n',
              '_VL53 = CDLL(_PATH / _NAME)\n'
              '# PATCHED_64BIT\n'
              '_VL53.get_configuration.restype = c_void_p\n'
              '_VL53.get_motion_configuration.restype = c_void_p\n', 1)
s = s.replace("self._configuration = _VL53.get_configuration(i2c_addr << 1, self._i2c_rd_func, self._i2c_wr_func, self._sleep_func)",
              "self._configuration = c_void_p(_VL53.get_configuration(i2c_addr << 1, self._i2c_rd_func, self._i2c_wr_func, self._sleep_func))")
s = s.replace("self._motion_configuration = _VL53.get_motion_configuration()",
              "self._motion_configuration = c_void_p(_VL53.get_motion_configuration())")
assert s.count("c_void_p(_VL53.get_") == 2, "patch did not apply"
p.write_text(s)
print(f"Patched {p}")
