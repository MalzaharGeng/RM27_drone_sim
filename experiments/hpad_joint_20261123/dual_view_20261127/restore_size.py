"""Restore the owned Gazebo viewer window, without changing any simulator setting."""
import argparse
import ctypes as c
import re, subprocess, time
from pathlib import Path
L=c.c_long; U=c.c_ulong; P=c.c_void_p; I=c.c_int
class Message(c.Structure):
    _fields_=[('type',I),('serial',U),('send_event',I),('display',P),('window',U),
              ('message_type',U),('format',I),('data',L*5)]
class Hints(c.Structure):
    _fields_=[('flags',L)]+[(k,I) for k in ('x','y','width','height','min_width','min_height','max_width',
        'max_height','width_inc','height_inc','min_aspect_x','min_aspect_y','max_aspect_x','max_aspect_y',
        'base_width','base_height','win_gravity')]
class Event(c.Union):
    _fields_=[('message',Message),('pad',L*24)]
x=c.CDLL('libX11.so.6')
def fn(name,ret,*types):
    f=getattr(x,name); f.restype=ret; f.argtypes=types
    return f
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('pid_file', type=Path)
parser.add_argument('--cap', action='store_true')
parser.add_argument('--width', type=int, default=960)
parser.add_argument('--height', type=int, default=540)
args=parser.parse_args()
if min(args.width,args.height)<=0:
    parser.error('window dimensions must be positive')
d=fn('XOpenDisplay',P,c.c_char_p)(None)
if not d: raise SystemExit('No X display')
root=fn('XDefaultRootWindow',U,P)(d)
atom=fn('XInternAtom',U,P,c.c_char_p,I)
send=fn('XSendEvent',I,P,U,I,L,c.POINTER(Event))
move=fn('XMoveResizeWindow',I,P,U,I,I,c.c_uint,c.c_uint)
sync=fn('XSync',I,P,I)
parent=int(args.pid_file.read_text())

def owned(pid):
    while pid not in (parent,0,1):
        try:
            status=Path(f'/proc/{pid}/status').read_text()
        except FileNotFoundError:
            return False
        m=re.search(r'^PPid:\s*(\d+)',status,re.M)
        pid=int(m[1]) if m else 0
    return pid==parent

win=None
for _ in range(34):
    tree=subprocess.check_output(['xwininfo','-root','-tree'],text=True)
    for candidate in re.findall(r'(0x[a-f0-9]+) "Gazebo Sim":',tree):
        p=subprocess.run(['xprop','-id',candidate,'_NET_WM_STATE','_NET_WM_PID'],
                         text=True,capture_output=True)
        pid=re.search(r'_NET_WM_PID\(CARDINAL\) = (\d+)',p.stdout)
        if p.returncode==0 and pid and owned(int(pid[1])):
            win=int(candidate,16)
            props=p.stdout
            break
    if win:
        break
    time.sleep(1)
if not win: raise SystemExit('Owned Gazebo window not found')
print('before',props,flush=True)
if args.cap:
    h=Hints(); supplied=L()
    fn('XGetWMNormalHints',I,P,U,c.POINTER(Hints),c.POINTER(L))(d,win,c.byref(h),c.byref(supplied))
    h.flags|=(1<<5)
    h.max_width=args.width; h.max_height=args.height
    fn('XSetWMNormalHints',None,P,U,c.POINTER(Hints))(d,win,c.byref(h))
if 'MAXIMIZED' in props or 'FULLSCREEN' in props:
    for a,b in [(b'_NET_WM_STATE_MAXIMIZED_HORZ',b'_NET_WM_STATE_MAXIMIZED_VERT'),(b'_NET_WM_STATE_FULLSCREEN',None)]:
        m=Event(); msg=m.message
        msg.type=33; msg.display=d; msg.window=win; msg.message_type=atom(d,b'_NET_WM_STATE',0)
        msg.format=32; msg.data[:]=[0,atom(d,a,0),atom(d,b,0) if b else 0,1,0]
        send(d,root,0,(1<<19)|(1<<20),c.byref(m))
    sync(d,0)
    time.sleep(.4)
move(d,win,320,120,args.width,args.height)
sync(d,0)
time.sleep(.5)
print(subprocess.check_output(['xwininfo','-id',hex(win)],text=True),flush=True)
