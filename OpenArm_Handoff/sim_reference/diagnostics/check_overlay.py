"""Smoke test plotting with simulated packet rows in a temporary directory, not experimental evidence."""
from common import *
from wire_overlay import overlay
import tempfile,json
with tempfile.TemporaryDirectory() as tmp:
    folder=Path(tmp)
    base=json.loads((LOG/'session.json').read_text())['start_ns']
    with (folder/'decoded.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow('bus joint kind kernel_ns q_deg v_deg_s tau_Nm'.split())
        for i in range(len(t)):
            for j in (4,6,1):
                for k,val in [('mit_tx',out[i]),('feedback',fb[i])]:
                    w.writerow(['can0',j,k,base+round(t[i]*1e9)-500,val[j-1],0.,0.])
    overlay(LOG,folder)
    assert len(list(folder.glob('*.png')))==3
print('Synthetic overlay pipeline OK. No actual TX inferred.')
