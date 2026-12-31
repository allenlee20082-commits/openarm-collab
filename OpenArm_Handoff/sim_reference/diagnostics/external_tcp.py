"""Offline CSV analysis. Poses must already share the calibrated world frame and tool point."""
import sys,csv
import numpy as np
from scipy.spatial.transform import Rotation
with open(sys.argv[1]) as f: rows=list(csv.DictReader(f))
if not rows:raise SystemExit('No measured samples. Template only.')
for r in rows:
    def read(prefix):return np.array([float(r[prefix+'_'+x]) for x in 'x_mm y_mm z_mm roll_deg pitch_deg yaw_deg'.split()])
    a,b=read('fk'),read('external')
    if not np.isfinite([a,b]).all():raise SystemExit('Invalid value')
    u,v=Rotation.from_euler('xyz',[a[3:],b[3:]],degrees=True)
    print(r['id'],'external - FK mm',b[:3]-a[:3],'norm mm',np.linalg.norm(b[:3]-a[:3]),'angle deg',np.rad2deg((v*u.inv()).magnitude()))
