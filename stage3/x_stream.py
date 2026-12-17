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
class XImage(c.Structure):
    _fields_=[('width',c.c_int),('height',c.c_int),('offset',c.c_int),('format',c.c_int),('data',c.c_void_p)]
x.XGetImage.restype=c.POINTER(XImage)
def shot(w):
    a,b,ww,hh,border,depth,rt=[c.c_int() for _ in range(7)]
    x.XGetGeometry(d,w,c.byref(rt),c.byref(a),c.byref(b),c.byref(ww),c.byref(hh),c.byref(border),c.byref(depth))
    img=x.XGetImage(d,w,0,0,ww,hh,c.c_ulong(-1),2)
    if not img:return
    frame=np.frombuffer(c.string_at(img.contents.data,ww.value*hh.value*4),np.uint8).reshape(hh.value,ww.value,4)
    x.XDestroyImage(img)
    return cv2.cvtColor(frame,cv2.COLOR_BGRA2BGR)
import struct,sys
cv2.setNumThreads(1)
while True:
    for w,k in targets():
        im=shot(w)
        if im is None:continue
        blob=cv2.imencode('.jpg',im,[cv2.IMWRITE_JPEG_QUALITY,88])[1].tobytes()
        sys.stdout.buffer.write(struct.pack('<BI',['stone','cloud','voxel'].index(k),len(blob))+blob)
    sys.stdout.buffer.flush()
    time.sleep(.13)
