"""可选 CPU 算子，只做几何传播和距离计算。策略、约束和控制出口共享同一份 Python。"""
from pathlib import Path
import ctypes as ct
import numpy as np
import os

def load():
    f=Path(__file__).with_name('libconcept_geometry.so')
    if os.name!='posix' or not f.is_file() or os.environ.get('CONCEPT_GEOMETRY')=='numpy':return None
    lib=ct.CDLL(str(f.absolute()))
    if lib.concept_api()!=27704:raise RuntimeError('concept geometry library mismatch')
    lib.plane27.argtypes=[ct.c_void_p]*10
    lib.advance.argtypes=[ct.c_int]*3+[ct.c_void_p]*6
    lib.sweep.argtypes=[ct.c_int]*2+[ct.c_double]*3+[ct.c_void_p]*5
    return lib

NATIVE=load()

def dense(a,shape,out=False):
    if not out:a=np.ascontiguousarray(a,dtype='d')
    if (a.shape!=shape or a.dtype!=np.float64 or not a.flags.c_contiguous or
            not a.flags.aligned or (out and not a.flags.writeable)):
        raise ValueError('geometry buffer shape')
    return a

def advance(p,x,y,h,room,half,tv,tr,lead,aim,*params):
    n,m=x.shape
    k=len(p.x)
    if k<2 or not room>0:raise ValueError('invalid horizon')
    road=dense(np.column_stack((p.x,p.axis,p.left,p.right)),(k,4))
    meta=dense(np.column_stack(params),(n,11))
    cfg=dense([room,half,tv,tr,lead,float(aim is not None),*(aim[:3]if aim else (0.,0.,0.))],(9,))
    arrays=[road,meta,cfg,*[dense(a,(n,m),True) for a in (x,y,h)]]
    if not NATIVE.advance(n,m,k,*(a.ctypes.data for a in arrays)):
        raise ValueError('geometry rollout rejected')

def sweep(a,b,h,pad,gap,back,front,width):
    n,m=a.shape
    args=[dense(v,(n,m)) for v in (a,b,h,np.broadcast_to(pad,(n,m)))]
    args.append(dense(gap,(n,m),True))
    if not NATIVE.sweep(n,m,back,front,width,*(v.ctypes.data for v in args)):
        raise ValueError('geometry sweep rejected')
