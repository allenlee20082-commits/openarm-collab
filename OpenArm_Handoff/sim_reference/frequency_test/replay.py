"""Sensitivity to the recorded 100 Hz controller clock. No ROS or CAN I/O."""
from pathlib import Path
import csv
import subprocess
import sys
import tempfile

import numpy as np

from summarize import BASE, LOG, STEP, encoded_steps

T = 17.600250833614254
RATES = (50, 75, 100, 200)


def sample(t, n):
    # Empirical timing rule for this JTC and setup. Check against every trace
    # before extrapolating. t=0 is the first changed controller output.
    ticks = (t + .010) * n / T
    return np.minimum(1 + np.floor(ticks).astype(int), n)


def replay(folder, tool):
    with LOG.open() as f:
        recorded = np.array([(float(r['time_s']), float(r['output_deg']))
                             for r in csv.DictReader(f)
                             if r['side'] == 'right' and r['joint'] == '4'])
    t_real, q_real = recorded.T
    if np.min(np.diff(t_real)) < .005 or np.max(np.diff(t_real)) > .015:
        raise ValueError('Incomplete real timing record')
    output = []
    for hz in RATES:
        raw = np.loadtxt(folder/f'mock_{hz}.csv', delimiter=',', skiprows=1)
        t, q = raw[:, 0], raw[:, 4]
        n = int(np.ceil(T * hz))
        u = np.linspace(0., 1., n+1)
        path = q[0] + (q[-1]-q[0]) * (3*u**2 - 2*u**3)
        codes = np.r_[0, np.cumsum(encoded_steps(tool, path))]
        for stamp, ref in [(t*1e-9, q)] + ([(t_real, q_real)] if hz == 50 else []):
            changed = np.flatnonzero(abs(np.diff(ref)) > 1e-10) + 1
            first, last = changed[0], changed[-1]+1
            idx = sample(stamp[first:last]-stamp[first], n)
            np.testing.assert_allclose(path[idx], ref[first:last], rtol=0, atol=1.e-8,
                                       err_msg='Timing estimate does not match observations')
        # Overlapping windows every 100 ticks. These are not independent trials.
        trials = []
        for i in range(0, len(t_real)-1763, 100):
            idx = sample(t_real[i:i+1762]-t_real[i], n)
            idx = np.r_[0, idx[:np.flatnonzero(idx == n)[0]+1]]
            steps = np.diff(codes[idx])
            trials.append([np.mean(np.diff(idx)==0)*100, np.max(np.diff(path[idx])),
                           np.sum(steps >= 2), np.max(steps)*STEP])
        holds, peaks, jumps, mit_peaks = np.array(trials).T
        output.append(dict(hz=hz, windows=len(trials),
                           j4_max_hold_pct=round(max(holds),3),
                           j4_max_step_deg=round(max(peaks),7),
                           j4_min_ge2=int(min(jumps)), j4_max_ge2=int(max(jumps)),
                           j4_mit_max_step_deg=round(max(mit_peaks),7)))
    with (folder/'timing_replay.csv').open('w',newline='') as f:
        w = csv.DictWriter(f, fieldnames=output[0].keys())
        w.writeheader()
        w.writerows(output)


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as tmp:
        tool = Path(tmp)/'j4_codes'
        subprocess.run(['g++','-std=c++17',str(BASE/'j4_codes.cpp'),'-lopenarm_can','-o',str(tool)],check=True)
        replay(Path(sys.argv[1]),tool)
