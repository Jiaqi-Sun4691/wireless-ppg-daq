"""Check binary STL edge incidence, orientation, area and volume. Standard library only."""
from pathlib import Path
import struct, collections, math
def minus(u,v): return tuple(a-b for a,b in zip(u,v))
def dot(u,v): return sum(a*b for a,b in zip(u,v))
def cross(u,v):return tuple(u[(i+1)%3]*v[(i+2)%3]-u[(i+2)%3]*v[(i+1)%3] for i in range(3))
def check(path):
    data=path.read_bytes()
    n=struct.unpack_from('<I',data,80)[0]
    assert len(data)==84+50*n
    edges=collections.Counter();sixvol=0;zero=0
    for f in struct.iter_unpack('<12fH',data[84:]):
        a,b,c=f[3:6],f[6:9],f[9:12]
        vec=cross(minus(b,a),minus(c,a))
        if dot(vec,vec)==0: zero+=1
        sixvol+=dot(a,cross(b,c));edges.update(((a,b),(b,c),(c,a)))
    bad=sum(1 for e,m in edges.items() if m!=1 or edges[e[::-1]]!=1)
    print(f'{path.name:24} {n:6} triangles   volume {sixvol/6:8.2f} mm3   bad edges {bad}   degenerate {zero}')
    return not bad and not zero and sixvol>0 and math.isfinite(sixvol)
if __name__=='__main__':
    files=sorted((Path(__file__).resolve().parents[1]/'mechanical'/'stl').glob('*.stl'))
    assert files and all([check(f) for f in files])
