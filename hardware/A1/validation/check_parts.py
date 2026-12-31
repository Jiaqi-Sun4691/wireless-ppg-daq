import csv, json
from pathlib import Path
from collections import Counter
here=Path(__file__).resolve().parents[1]
def data(name):
    with open(here/'assembly'/name,encoding='utf-8') as f:return list(csv.DictReader(f,delimiter='\t'))
a=data('bom.tsv')
refs=Counter()
for r in a:
    pins=r['Refs'].split()
    assert len(pins)==int(r['Qty'])
    refs.update(pins)
b=data('placement.tsv')
assert refs==Counter(r['Ref'] for r in b) and max(refs.values())==1
d=json.loads((here/'mechanical/dimensions.json').read_text())
loc={r['Ref']:[float(r['X_from_mid_mm']),float(r['Y_from_antenna_edge_mm']),r['Side']] for r in b}
for k,v in dict(U2='ppg',U3='imu',J1='usb',J2='battery_header',SW1='slider',SW2='reset',SW3='boot',D1='charge_led').items():
    assert loc[k]==d[v]+['Bottom' if k in ['SW2','SW3','D1','U2'] else 'Top'],k
print('BOM and placement agree on',len(refs),'parts. Eight enclosure landmarks verified against placement.')
