"""Python 3. Battery-side inputs, USB disconnected. No external packages."""
import argparse,csv,math
def estimate(path):
    with open(path,encoding='utf-8-sig',newline='') as f:
        rows=csv.DictReader(f)
        area=0.;t0=tlast=ilast=None;step=0.
        for row in rows:
            t,i=float(row['time_s']),float(row['battery_mA'])
            if not math.isfinite(t+i) or i<0: raise ValueError('Expected discharge-only data, time in seconds, current in mA')
            if tlast is None:t0=t
            else:
                dt=t-tlast
                if dt<=0:raise ValueError('time_s must increase strictly')
                step=max(step,dt);area+=dt*(i+ilast)*.5
            tlast,ilast=t,i
        if t0==tlast or area<=0:raise ValueError('Need a nonzero discharge profile')
        return area/(tlast-t0),area/3600,tlast-t0,step
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--mah',type=float,default=500)
    p.add_argument('--usable',type=float,default=.8)
    p.add_argument('--hours',type=float,default=8)
    p.add_argument('--trace',help='CSV with time_s,battery_mA')
    a=p.parse_args()
    if not (0<a.usable<=1 and a.mah>0 and a.hours>0):p.error('Invalid parameters')
    q=a.mah*a.usable
    print(f'Capacity budget {q:.1f} mAh | mean limit for {a.hours:g} h = {q/a.hours:.2f} mA')
    if a.trace:
        i,charge,duration,gap=estimate(a.trace)
        print(f'{duration:.3f} s | max gap {gap:.6f} s | {charge:.4f} mAh | mean {i:.3f} mA | extrapolated {q/i:.2f} h')
    else:
        print('Assumed battery_mA,estimated_h')
        for i in (20,30,35,40,50,65,80,100): print(f'{i},{q/i:.2f}')
    print('Charge CC nominal mA %.1f | upper mA %.1f | ideal CC-only time %.2f h'%(890/4.99,975/(4.99*.99),a.mah*4.99/890))
if __name__=='__main__':main()
