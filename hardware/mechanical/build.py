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
W,L,H=D['case_width'],D['case_length'],D['case_height']
w,l,t=D['pcb_width'],D['pcb_length'],D['pcb_thickness']
c=D['board_clearance']; y=D['pcb_center_y']; z=D['pcb_bottom_z']; seam=D['lid_z']
r=D['ppg_diameter']/2+D['ppg_clearance']; win=D['aperture']/2
assert 0.1<=seam-z-t<=0.35 and w/2+c<12 and r<9 and 0<r-win<2.2
assert abs(y+l/2+D['antenna_overhang']-12.5)<.001
assert abs(D['module_origin_y']+11-12.5)<.001
assert z-D['ppg_height']>=1.25
def fasteners(a,upper=False):
    for i in [-1,1]:
        for j in [-1,1]:
            xx,yy=i*D['bolt_dx'],j*D['bolt_dy']
            a=a.cut(disk(1.15,-1,H+1,xx,yy))
            if upper: a=a.cut(disk(2.25,11.2,H+1,xx,yy))
            else:
                # M2 nut pocket, across flats 4.35, open from bottom
                a=a.cut(cq.Workplane('XY').polygon(6,4.35/math.cos(math.pi/6)).extrude(3.85).translate((xx,yy,-1)))
    return a
def base(wrist=False):
    a=box(W,L,0,seam,r=3.4).edges('<Z').fillet(.6)
    # Two long ledges under the PCB, end stops, and an open antenna bay.
    a=a.cut(box(w-2.6,l+2*c,1.2,7,0,y))
    a=a.cut(box(w+2*c,l+2*c,z,7,0,y))
    a=a.cut(box(15.6,7.5,1.2,7,0,9.1))
    # Rear cable throat, no sharp bends into a solder joint.
    a=a.cut(box(7,6,2.0,7,0,-13))
    if wrist:
        # Locate the disc with two partial circular fences; relief for the lead.
        a=a.cut(disk(win,-1,2,0,y))
        fence=disk(r+1.15,1.2,4.12,0,y).cut(disk(r,1,4.5,0,y)).cut(box(7,6,0,5,0,y-8))
        a=a.union(fence)
        gap=D['strap_gap']; length=D['strap_width']+2*D['strap_side_margin']
        for side in [-1,1]:
            wid=gap+4.4
            xc=side*(W/2+wid/2-1)
            lug=box(wid,length+5.2,0,seam,xc,0,2.4)
            lug=lug.cut(box(gap,length,-1,7,side*(W/2+gap/2),0,.55))
            lug=lug.edges('not |Z').fillet(.35)
            a=a.union(lug)
    return fasteners(a)
def lid():
    a=box(W,L,seam,H,r=3.4).edges('>Z').fillet(1.05)
    a=a.cut(box(w-2.4,25.6,5,12.4,r=.8))
    a=a.cut(box(7,6,5,8.5,0,-13))
    # Orientation mark along +Y (antenna edge).
    a=a.cut(cq.Workplane('XY').polyline([(-2,8),(2,8),(0,11)]).close().extrude(1).translate((0,0,13.55)))
    return fasteners(a,True)
def saddle(d,probe=False):
    # Local X follows rim tangent. Saddle approximates a short circular cylinder.
    R=d/2+D['liner_compressed']
    height=3.6 if probe else 5.2
    if probe:
        a=box(34,21,-6,3.4,r=2.5)
        # 16 mm module loaded from above. Retain by removable opaque adhesive annulus.
        a=a.cut(disk(r,0,5)).cut(box(6,6,0,5,0,-9))
        # Two 5 mm straps run around the rim clear of the optical face.
        for s in [-1,1]:
            a=a.cut(box(5.8,24,-2.45,-.65,12.7*s,0))
    else:
        a=box(22,24,-8,0.6,r=1.8)
        for s in [-1,1]:
            a=a.cut(box(8.7,28,-3.75,-1.55,5.35*s,0))
    a=a.cut(cylinder_x(R,55,-R-height))
    if not probe: a=base().union(a)
    return a
def gauges():
    board=box(w,l,z,z+t,0,y)
    mod=box(D['module_width'],D['module_length'],z+t,z+t+D['module_height'],0,D['module_origin_y']+2.7)
    sensor=disk(D['ppg_diameter']/2,1.2,1.2+D['ppg_height'],0,y)
    u,v,k=D['imu_gauge']
    imu=box(u,v,12.15-k,12.15,0,-3)
    return {'board':board,'module':mod,'sensor':sensor,'imu':imu}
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
    for d in ('stl','step'): (HERE/d).mkdir(exist_ok=True)
    top=lid(); bot=base(True); g=gauges()
    publish('wrist-base',bot);publish('common-lid',top,True)
    publish('board-gauge',g['board'].union(g['module']))
    publish('ppg-gauge',g['sensor']);publish('imu-gauge',g['imu'])
    def assembly(name,parts):
        a=cq.Assembly(name=name)
        colors=['#263D53','#91B8CA','#138875','#BCC7C5','#E9AB41','#D16544']
        for i,(label,item) in enumerate(parts.items()):
            a.add(item,name=label,color=cq.Color(colors[i]))
            for lab,other in list(parts.items())[:i]:
                v=check(item,other)
                assert v<.00001,(label,lab,v)
        a.export(str(HERE/'step'/(name+'.step')))
        print(name,'no solid overlaps',flush=True)
    assembly('wrist',{'tray':bot,'cover':top,**g})
    for d in D['rim_diameters']:
        b=saddle(d); p=saddle(d,True)
        publish('wheel-base-'+str(d),b,side=True)
        publish('finger-saddle-'+str(d),p,side=True)
        assert check(g['sensor'].translate((0,-y,-1.2)),p)<.00001
        for item in [top,g['board'],g['module'],g['imu']]:assert check(b,item)<.00001
        if d==34:
            assembly('wheel-34',{'tray':b,'cover':top,'board':g['board'],'module':g['module'],'imu':g['imu']})
            assembly('finger-34',{'saddle':p,'probe':g['sensor'].translate((0,-y,-1.2))})
if __name__=='__main__':main()
