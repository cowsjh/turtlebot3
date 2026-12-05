"""2026-12-05 depth noise: the D435 aligned depth on a flat matte board/wall at 0.23-1.01 m (measure/scripts/depth_plane.py,
arm at LOOK, distance from the LiDAR) against the sim's sigma(z) = k z^2. Prints the tables of the report and draws its
figure. Run from the repo root."""
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'measure/scripts'))
import depth_plane as dp  # noqa: E402

RUN = ROOT / 'measure/bags/2026-12-05_135226_depth_plane'
SIM_RUN = ROOT / 'measure/bags/2026-12-05_141448_depth_plane'  # Isaac, k 0.0055, wall 1.6 m ahead, --targets
K_OLD, K_NEW = 0.08 / (385.0 * 0.05), 0.106 / (385.0 * 0.05)  # sim/build_robot.py DEPTH_NOISE before / after
TILTED = 10.0  # deg: a fit this far off square took in another surface; left out of spatial / static


def analyse(f):
    d = np.load(f)
    e, K = float(d['expected']), d['K']
    with np.errstate(all='ignore'):
        s, _ = dp.stats(d['frames'], K, e)
    z = d['frames'][:, dp.ROI[0], dp.ROI[1]].astype(float) * 1e-3
    wall = np.abs(np.median(z, 0) - e) < dp.GATE * e
    zs = np.where((z > 0) & wall, z, np.nan)
    with np.errstate(all='ignore'):
        m = np.nanmean(zs, 0)
    ok = wall & np.isfinite(m)
    v, u = np.mgrid[dp.ROI]
    xn, yn = (u - K[2]) / K[0], (v - K[3]) / K[1]
    p = np.stack([xn[ok] * m[ok], yn[ok] * m[ok], m[ok]], 1)
    c = p.mean(0)
    n = np.linalg.svd(p - c, full_matrices=False)[2][2]
    # static: the 60-frame mean image off its plane, what stays when the frame-to-frame noise is averaged out
    return dict(lidar=e, n=len(d['frames']), z=float(np.nanmedian(m[ok])), temporal=s['temporal'], spatial=s['spatial'],
                fill=s['fill'], wall=s['wall'], diff=s['plane'] - e,
                static=float(np.sqrt(np.mean(((p - c) @ n) ** 2))), tilt=float(np.degrees(np.arccos(abs(n[2])))))


rows = [analyse(f) for f in sorted(RUN.glob('*.npz'))]
# sim: the last two targets (0.35, 0.25 m) got no LiDAR distance (the sim /scan read all zeros by then): left out
sim_rows = [r for r in (analyse(f) for f in sorted(SIM_RUN.glob('*.npz')) if 'nan' not in f.name) if np.isfinite(r['z'])]
print(f"{'LiDAR m':>7s} {'n':>3s} {'z m':>6s} {'wall %':>6s} {'fill %':>6s} {'temporal':>8s} {'sim old':>7s} {'sim new':>7s} "
      f"{'spatial':>7s} {'static':>6s} {'tilt':>5s} {'diff mm':>7s}   (mm unless noted)")
for r in rows:
    flag = '  (tilted: spatial/static left out)' if r['tilt'] > TILTED else ''
    print(f"{r['lidar']:7.3f} {r['n']:3d} {r['z']:6.3f} {r['wall'] * 100:6.1f} {r['fill'] * 100:6.1f} "
          f"{r['temporal'] * 1e3:8.2f} {K_OLD * r['z'] ** 2 * 1e3:7.2f} {K_NEW * r['z'] ** 2 * 1e3:7.2f} "
          f"{r['spatial'] * 1e3:7.2f} {r['static'] * 1e3:6.2f} {r['tilt']:5.1f} {r['diff'] * 1e3:+7.1f}{flag}")
z = np.array([r['z'] for r in rows])
t = np.array([r['temporal'] for r in rows])
fit = z > 0.3  # below, the 1 mm depth unit decides (many pixels never change)
k = float(np.sum(t[fit] * z[fit] ** 2) / np.sum(z[fit] ** 4))
b, a = np.polyfit(np.log(z[fit]), np.log(t[fit]), 1)
print(f'k (sigma = k z^2, z > 0.3 m) {k:.4f} /m -> subpixel {k * 385 * 0.05:.3f} px (sim was {K_OLD:.4f}, 0.080 px)')
print(f'power fit sigma = {np.exp(a):.4f} z^{b:.2f}')
clean = [r for r in rows if r['tilt'] <= TILTED]
print(f"static {min(r['static'] for r in clean) * 1e3:.1f}-{max(r['static'] for r in clean) * 1e3:.1f} mm, "
      f"diff {min(r['diff'] for r in clean) * 1e3:+.0f} to {max(r['diff'] for r in clean) * 1e3:+.0f} mm "
      f"(median {np.median([r['diff'] for r in clean]) * 1e3:+.0f})")

print('sim (rendered depth, k 0.0055):')
for r in sim_rows:
    print(f"{r['lidar']:7.3f} {r['n']:3d} {r['z']:6.3f} temporal {r['temporal'] * 1e3:6.2f} model {K_NEW * r['z'] ** 2 * 1e3:6.2f} "
          f"spatial {r['spatial'] * 1e3:6.2f} static {r['static'] * 1e3:5.2f} diff {r['diff'] * 1e3:+5.1f}")
zs, ts = np.array([r['z'] for r in sim_rows]), np.array([r['temporal'] for r in sim_rows])
print(f'sim k {np.sum(ts * zs ** 2) / np.sum(zs ** 4):.4f} /m')

zz = np.linspace(0.2, 1.1, 100)
fig, ax = plt.subplots(figsize=(6, 4))
ax.plot(z, t * 1e3, 'o', color='k', label='real, temporal (frame to frame)')
ax.plot([r['z'] for r in clean], [r['static'] * 1e3 for r in clean], 's', mfc='none', color='0.4',
        label='real, static (60-frame mean off plane)')
ax.plot(zs[zs < 1.1], ts[zs < 1.1] * 1e3, '^', color='tab:blue', label='sim rendered, temporal')
ax.plot(zz, K_OLD * zz ** 2 * 1e3, '--', color='tab:blue', label=f'sim before, k {K_OLD:.4f}')
ax.plot(zz, K_NEW * zz ** 2 * 1e3, '-', color='tab:blue', label=f'sim now, k {K_NEW:.4f}')
ax.set_xlabel('depth z (m)')
ax.set_ylabel('sigma (mm)')
ax.set_title('D435 aligned depth noise on a flat matte plane')
ax.grid(alpha=0.3)
ax.legend(fontsize=8)
fig.tight_layout()
fig.savefig(Path(__file__).with_name('2026-12-05 depth noise real vs sim.png'), dpi=120)
