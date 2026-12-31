"""KiCad 10 Python (pcbnew). Check the mounting datums and report via-to-SMD pad overlap."""
from pathlib import Path
import json, pcbnew as k
root=Path(__file__).resolve().parents[1]
d=json.loads((root/'mechanical/dimensions.json').read_text())
b=k.LoadBoard(str(root/'pcb/PPG-Node-A0.kicad_pcb'))
points=[s.GetStart() for s in b.GetDrawings() if s.GetLayer()==k.Edge_Cuts] + [s.GetEnd() for s in b.GetDrawings() if s.GetLayer()==k.Edge_Cuts]
left,right=min(p.x for p in points),max(p.x for p in points)
top,bottom=min(p.y for p in points),max(p.y for p in points)
m=b.FindFootprintByReference('U1')
def same(a,b):
    assert abs(a-b)<0.001,(a,b)
same(k.ToMM(right-left),d['pcb_width'])
same(k.ToMM(bottom-top),d['pcb_length'])
same(k.ToMM(b.GetDesignSettings().GetBoardThickness()),d['pcb_thickness'])
same(k.ToMM(m.GetPosition().y-top),11-d['antenna_overhang'])
same(k.ToMM(m.GetPosition().x-(left+right)//2),0)
same(k.ToMM(m.GetPosition().y-(top+bottom)//2),d['pcb_center_y']-d['module_origin_y'])
assert b.GetCopperLayerCount()==4
print('Board, thickness, module datum, antenna overhang and layer count OK')
for via in b.GetTracks():
    if via.Type()!=k.PCB_VIA_T:continue
    for pad in b.GetPads():
        if pad.HitTest(via.GetPosition(),int(via.GetDrillValue()/2)):
            raise ValueError('Check drill at '+str(via.GetPosition())+' '+pad.GetParent().GetReference()+' pad '+pad.GetNumber())
print('No via drill overlaps a pad')
