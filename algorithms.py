"""Pure numerical functions, independent of ROS; all distances in metres."""
import math
import numpy as np
from scipy.ndimage import distance_transform_edt, binary_propagation, generate_binary_structure


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def rotation(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def rotation3(q):
    a = np.array([q.x,q.y,q.z,q.w], dtype=float)
    n = np.linalg.norm(a)
    if n < 1e-8:
        return np.eye(3)
    x,y,z,w = a/n
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def map_options(grid, resolution, start, target, clearance=.30, visited=()):
    """Return reachable goal cell if known, otherwise candidate frontier cells.
    Cells are (row,col); unknown cells are never traversed. No hardcoded map.
    """
    h,w=grid.shape
    def inside(p): return 0<=p[0]<h and 0<=p[1]<w
    if not inside(start): return False, []
    free=(grid>=0)&(grid<=25)
    occupied=grid>25
    dist=distance_transform_edt(~occupied)*resolution if occupied.any() else np.full(grid.shape,100.)
    safe=free&(dist>=clearance)
    seed=np.zeros(grid.shape,bool)
    if not safe[start]:
        cells=np.argwhere(safe)
        if not len(cells): return False,[]
        d=np.linalg.norm(cells-np.array(start),axis=1)*resolution
        if d.min()>.30: return False,[]
        seed[tuple(cells[d.argmin()])]=True
    else: seed[start]=True
    reached=binary_propagation(seed,mask=safe,structure=generate_binary_structure(2,1))
    direct=bool(inside(target) and reached[target])
    unknown=grid<0
    if not unknown.any(): return direct,[]
    unknown_dist=distance_transform_edt(~unknown)*resolution
    band=reached&(unknown_dist>=.15)&(unknown_dist<=.55)
    candidates=np.argwhere(band)
    if not len(candidates): return direct,[]
    d_start=np.linalg.norm(candidates-np.array(start),axis=1)*resolution
    d_goal=np.linalg.norm(candidates-np.array(target),axis=1)*resolution
    scores=d_goal+.25*d_start-0.3*np.minimum(dist[tuple(candidates.T)],.65)
    scores[d_start<.35]+=50
    for p in visited:
        d=np.linalg.norm(candidates-np.array(p),axis=1)*resolution
        scores+=8*np.exp(-d*d/(2*.4**2))
    order=np.argsort(scores)
    result=[]
    for i in order:
        p=tuple(map(int,candidates[i]))
        if d_start[i]<.30: continue
        if all(np.linalg.norm(np.array(p)-q)*resolution>.45 for q in result):
            result.append(p)
        if len(result)>=12: break
    return direct,result
