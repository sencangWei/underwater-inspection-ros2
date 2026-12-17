import ctypes as c,numpy as np,cv2,time,os
x=c.CDLL('libX11.so.6')
x.XOpenDisplay.restype=c.c_void_p
d=c.c_void_p(x.XOpenDisplay(None))
root=x.XDefaultRootWindow(d)
def children(w):
    root0,parent=c.c_ulong(),c.c_ulong()
    kids=c.POINTER(c.c_ulong)()
    count=c.c_uint()
    x.XQueryTree(d,w,c.byref(root0),c.byref(parent),c.byref(kids),c.byref(count))
    result=list(kids[:count.value]) if count.value else []
    if kids:x.XFree(kids)
    return result
def targets():
    for w in [i for f in children(root) for i in children(f)]:
        name=c.c_char_p()
        x.XFetchName(d,w,c.byref(name))
        title=(name.value or b'').decode(errors='ignore')
        if name:x.XFree(name)
        if 'Stonefish Simulator' in title or '.rviz' in title:
            yield w,'stone' if 'Stonefish' in title else 'cloud' if 'cloud' in title else 'voxel'

class Mouse(c.Structure):
    _fields_=[(k,c.c_int if k in ['type','send','x','y','xr','yr','state','button','same'] else c.c_ulong) for k in 'type serial send display window root sub time x y xr yr state button same'.split()]+[('pad',c.c_long*16)]
def send(w,kind,btn,a,b,state=0):
    t=int(time.monotonic()*1000)
    msg=Mouse(kind,0,1,d.value,w,root,0,t,a,b,a,b,state,btn,1)
    x.XSendEvent(d,w,1,0,c.byref(msg))
    x.XFlush(d)

import sys
# Stonefish uses SDL native pointer input. RViz accepts Qt synthetic events.
xt=c.CDLL('/tmp/libXtst.so.6')
held=0
def stone(w,kind,button,a,b):
    global held
    if kind==4:
        x.XRaiseWindow(d,w)
        x.XSetInputFocus(d,w,1,0)
    x.XWarpPointer(d,0,w,0,0,0,0,a,b)
    x.XSync(d,0)
    if kind in (4,5):
        if button==1:button=3
        if kind==4 and held:
            xt.XTestFakeButtonEvent(d,held,0,0)
        xt.XTestFakeButtonEvent(d,button,int(kind==4),0)
        held=button if kind==4 else 0
        x.XSync(d,0)
        if kind==4 and button in (2,3):
            time.sleep(.09)
    elif held:
        time.sleep(.004)
for line in sys.stdin:
    i,kind,button,a,b,state=map(int,line.split())
    key=['stone','cloud','voxel'][i]
    w=next((w for w,k in targets() if k==key),None)
    if not w:continue
    if not i:
        stone(w,kind,button,a,b)
        continue
    if i and children(w):
        child=children(w)[0]
        px,py,ww,hh,border,depth,rt=[c.c_int() for _ in range(7)]
        x.XGetGeometry(d,child,c.byref(rt),c.byref(px),c.byref(py),c.byref(ww),c.byref(hh),c.byref(border),c.byref(depth))
        if a>=px.value or state:
            w=child
            a-=px.value
            b-=py.value
    send(w,kind,button,a,b,state)
if held:
    xt.XTestFakeButtonEvent(d,held,0,0)
    x.XFlush(d)
