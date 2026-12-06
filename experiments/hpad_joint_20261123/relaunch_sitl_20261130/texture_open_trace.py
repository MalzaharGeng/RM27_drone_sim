"""Record candidate model and texture reads after the pre-launch hash check."""
import ctypes
import os
from pathlib import Path
import struct
import sys

model, out = map(Path, sys.argv[1:])
libc = ctypes.CDLL(None, use_errno=True)
fd = libc.inotify_init1(os.O_CLOEXEC)
if fd < 0:
    raise OSError(ctypes.get_errno(),"inotify_init1")
files = (model/"model.sdf", *sorted((model/"meshes").glob("*.png")))
watch = {}
for path in files:
    wd = libc.inotify_add_watch(fd, os.fsencode(path), 0x20)  # IN_OPEN
    if wd < 0:
        raise OSError(ctypes.get_errno(),str(path))
    watch[wd] = path.relative_to(model).as_posix()
(out/"f04_watch_ready").touch()
event = struct.Struct("iIII")
with (out/"f04_opened.txt").open("w",buffering=1) as report:
    seen = set()
    while True:
        data = os.read(fd,65536)
        at = 0
        while at < len(data):
            wd,mask,_,ext = event.unpack_from(data,at)
            at += event.size+ext
            if mask & 0x20 and wd not in seen:
                report.write(watch[wd]+"\n")
                seen.add(wd)
