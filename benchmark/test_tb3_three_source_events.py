import csv
import json
import tempfile
import unittest
from pathlib import Path
from tb3_three_source_events import normalize

class ThreeSourceExport(unittest.TestCase):
    def test_normalized_events_and_clock_order(self):
        with tempfile.TemporaryDirectory() as directory:
            d=Path(directory);pairs=[];rows=[]
            for i in range(5):
                a=1_000_000_000+i*100_000_000;t=a+50_000_000
                rows.extend([(t,"clock",0,0),(t,"wheel",1,3),(t,"imu",.2,0),(t,"flow",.1,.02)])
                pairs.append(dict(start_ns=a,stamp_ns=t,reason="ok",vx=.1,vy=.02,wz=.2))
            with (d/"raw.csv").open("w") as f:
                w=csv.writer(f);w.writerow(("stamp_ns","kind","v0","v1"));w.writerows(rows)
            (d/"raw.flow.jsonl").write_text("".join(json.dumps(p)+"\n" for p in pairs))
            events,counts=normalize(d,dict(radius_m=.1,track_m=.5))
            self.assertEqual(counts,dict(flow=5,imu=5,wheel=5,clock=5))
            self.assertEqual(events[3][1],"clock")
            self.assertEqual(events[2][4],.2)
            self.assertEqual(events[2][6],.4)
            pairs[0]["vx"]=.4
            (d/"raw.flow.jsonl").write_text("".join(json.dumps(p)+"\n" for p in pairs))
            with self.assertRaisesRegex(ValueError,"identity"):normalize(d,dict(radius_m=.1,track_m=.5))

if __name__=="__main__":unittest.main()
