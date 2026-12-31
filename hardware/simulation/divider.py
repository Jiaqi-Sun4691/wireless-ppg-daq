"""First-order board-side input check. Ideal low-impedance sensor output, high-impedance ADC."""
from math import pi, sqrt
r4,r5,c4=10e3,20e3,100e-9
gain=r5/(r4+r5)
tau=(r4*r5/(r4+r5))*c4
print(f'DC gain = {gain:.6f}, time constant = {tau*1000:.3f} ms, pole = {1/(2*pi*tau):.2f} Hz')
print(f'3.3 V at TP3 -> {3.3*gain:.3f} V at GPIO2')
for f in [1,2.5,10.4,50,100]:
    print(f'{f:5.1f} Hz   {gain/sqrt(1+(2*pi*f*tau)**2):.6f} V/V')
