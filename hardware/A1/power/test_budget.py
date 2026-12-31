from budget import estimate
from pathlib import Path
import tempfile,unittest
class TestTrace(unittest.TestCase):
    def test_integral(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'trace.csv'
            p.write_text('time_s,battery_mA\n0,0\n1,100\n3,0\n')
            self.assertEqual(estimate(p),(50,150/3600,3,2))
            for tail in ('0,1\n0,2','0,1','0,1\n1,-1','0,1\n1,nan'):
                p.write_text('time_s,battery_mA\n'+tail+'\n')
                with self.assertRaises(ValueError):estimate(p)
if __name__=='__main__':unittest.main()
