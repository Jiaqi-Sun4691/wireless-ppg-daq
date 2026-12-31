"""CadQuery 2.7.0. Run with python build.py. Coordinates use +Y toward antenna, +Z away from skin."""
from pathlib import Path
import json, math, sys
import cadquery as cq
from cadquery import exporters
HERE=Path(__file__).resolve().parent
D=json.loads((HERE/'dimensions.json').read_text())
def box(w,h,z0,z1,x=0,y=0,r=0):
    part=cq.Workplane('XY').box(w,h,z1-z0,centered=(True,True,False))
    if r: part=part.edges('|Z').fillet(r)
    return part.translate((x,y,z0))
def disk(rad,z0,z1,x=0,y=0):
    return cq.Workplane('XY').circle(rad).extrude(z1-z0).translate((x,y,z0))
def cylinder_x(rad,length,z):
    return cq.Workplane('YZ').circle(rad).extrude(length).translate((-length/2,0,z))
def bbox(b):
    a=b.val().BoundingBox()
    return [round(x,3) for x in (a.xlen,a.ylen,a.zlen)]
W,L,H=D['body']
w,l,t=D['pcb']
z=D['board_z']; seam=z+t+.15
front=D['overhang']/2+l/2
def loc(key):
    x,y=D[key];return x,l-front-y
def case(a,b):return box(W,L,a,b,r=3.6)
def bolts(part,n):
    for i in [-1,1]:
        for j in [-1,1]:
            x,y=i*19.35,j*15.2
            part=part.cut(disk(1.15,-1,H+10,x,y))
            if n==0:part=part.cut(cq.Workplane('XY').polygon(6,4.25/math.cos(math.pi/6)).extrude(3.35).translate((x,y,-1)))
            if n==2:part=part.cut(disk(2.25,15.9,H+10,x,y))
    return part
def ports(a):
    return a.cut(box(14.6,6,2.1,9.4,0,-21.45)).cut(box(5.2,6,3.7,7.35,10.55,-21.45))
def base(straps):
    a=case(0,seam).edges('<Z').fillet(.65)
    a=a.cut(box(w-1.6,l+.6,1.12,6,0,-2.7)).cut(box(w+.6,l+.6,z,6,0,-2.7))
    a=a.cut(box(15,6.4,2.9,6,0,16.15))
    x,y=loc('ppg')
    a=a.cut(box(4.6,6.8,-1,4,x,y,.6)).cut(box(6.25,8.45,-1,.66,x,y,.8))
    for p in ['reset','boot']:a=a.cut(disk(.95,-1,5,*loc(p)))
    a=a.cut(disk(.7,-1,5,*loc('charge_led')))
    if straps:
        gap=D['strap_slot'];k=D['strap']+1.2
        for s in [-1,1]:
            a=a.union(box(gap+5,k+5,.45,seam,s*(W/2+2),0,2.35))
            a=a.cut(box(gap,k,-1,6,s*(W/2+.5+gap/2),0,1.1))
    return bolts(ports(a),0)
def carrier():
    a=case(seam,D['cell_z'])
    a=a.cut(box(30.5,38.9,4.1,8.25,0,-.1)).cut(box(32.65,19,4.1,8.25,0,5.5))
    # Clearance for antenna, plug and harness service loop
    a=a.cut(box(16,7.7,4,10,0,16.1))
    a=a.cut(box(8.4,8.3,4,10,11.9,14.2,1.55))
    a=a.cut(box(32.6,7.4,4,8.25,0,-15.5))
    return bolts(ports(a),1)
def cover(d=None):
    a=case(D['cell_z'],H).edges('>Z').fillet(.85)
    a=a.cut(box(27.8,33.7,8.75,H-1.65,0,-2.2,1.15))
    a=a.cut(box(19,7,8.75,H-1.65,6.85,15.05,1.15))
    if d:
        rad=d/2+.7
        shoe=box(32,25,H-.6,H+10,r=2.8)
        shoe=shoe.cut(cylinder_x(rad,50,H+5.5+rad))
        for i in [-1,1]:shoe=shoe.cut(box(7.4,30,H+1.5,H+3.65,10.1*i))
        a=a.union(shoe)
    return bolts(a,2)
def gauges():
    board=box(w,l,z,z+t,0,-2.7)
    def above(label,a,b,c):
        return box(a,b,z+t,z+t+c,*loc(label))
    for label,a,b,c in [('usb',9.2,7.35,3.25),('slider',8.2,3.1,1.55),('imu',2.5,3,.9),('battery_header',6,4.5,3.05)]:
        board=board.union(above(label,a,b,c))
    board=board.union(box(1.4,2.2,4.7,5.65,11.3,-18.95))
    for p in ['reset','boot']:board=board.union(box(3,2.5,z-1.65,z,*loc(p)))
    board=board.union(box(3.3,5.6,z-1.6,z,*loc('ppg')))
    board=board.union(box(13.2,16.6,z+t,z+t+2.5,0,10.4))
    a,b,c=D['cell_max']
    return {'pcba-envelope':board,'cell-envelope':box(a,b,9.5,9.5+c,0,-2.2,1),'lens':box(6,8.2,-.1,.55,*loc('ppg'),.7)}
def check(a,b):
    return sum(s.Volume() for s in a.val().intersect(b.val()).Solids())
def publish(name,a,flip=False,side=False):
    assert a.val().isValid() and len(a.solids().vals())==1,name
    if flip: a=a.rotate((0,0,0),(1,0,0),180)
    if side: a=a.rotate((0,0,0),(1,0,0),90)
    a=a.translate((0,0,-a.val().BoundingBox().zmin))
    exporters.export(a,str(HERE/'stl'/(name+'.stl')), tolerance=.035,angularTolerance=.22)
    print(name,bbox(a),round(a.val().Volume(),1),flush=True)
def main():
    for out in ['stl','step']:(HERE/out).mkdir(exist_ok=True)
    g=gauges()
    m=carrier()
    publish('insulating-tray',m,True)
    for p in ['pcba-envelope','cell-envelope']:publish('gauge-'+p,g[p])
    for tag,d in [('wrist',None)]+[('rim-'+str(n),n) for n in D['rim_samples']]:
        b=base(not d);a=cover(d)
        if not d or d==34:publish('optical-face-'+('rim' if d else 'wrist'),b)
        publish('cover-'+tag,a,flip=not d,side=bool(d))
        assembly=cq.Assembly(name=tag)
        parts={'face':b,'tray':m,'lid':a,**g}
        for i,(label,obj) in enumerate(parts.items()):
            assembly.add(obj,name=label,color=cq.Color(['#183956','#78898B','#6099AD','#088676','#F1AF42','#8ACED6'][i]))
            for p,c in list(parts.items())[:i]:
                v=check(obj,c)
                assert v<.00001,(tag,label,p,v)
        print(tag,'nominal solid interference check passed',flush=True)
        if not d or d==34:assembly.export(str(HERE/'step'/(tag+'.step')))
if __name__=='__main__':main()
