"""Residual of the top samples by distance from the back edge. Usage: python profile.py <npz written by analyse.py>..."""
import numpy as np, sys
for f in sys.argv[1:]:
    d = np.load(f); u, res, hts = d['u'], d['res'], d['hts']
    print(f.split('/')[-1])
    # back edge is u = min (box X = base +X, so u min = farthest from the robot)
    for lo in np.arange(-0.116, -0.090, 0.002):
        k = (u >= lo) & (u < lo+.002)
        if k.any(): print('  u %.3f..%.3f n %4d  resid median %+.2f p90 %+.2f max %+.2f   height(boxZ) median %+.2f max %+.2f' % (
            lo, lo+.002, k.sum(), 1e3*np.median(res[k]), 1e3*np.quantile(res[k], .9), 1e3*res[k].max(), 1e3*np.median(hts[k]), 1e3*hts[k].max()))
    for lo in (0.10, 0.108):
        k = u >= lo
        print('  front strip u>=%.3f n %d resid median %+.2f max %+.2f height median %+.2f max %+.2f' % (lo, k.sum(), 1e3*np.median(res[k]), 1e3*res[k].max(), 1e3*np.median(hts[k]), 1e3*hts[k].max()))
