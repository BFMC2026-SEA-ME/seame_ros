import pandas as pd
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import uniform_filter1d
import matplotlib.pyplot as plt
from PIL import Image

# 1. Load data
df = pd.read_csv('arena_path.csv')
x = df['x'].values
y = df['y'].values
node_ids = df['node_id'].values
edge_ids = df['edge_id'].values

# 2. Cumulative arc-length parameterization
dx = np.diff(x)
dy = np.diff(y)
ds = np.sqrt(dx**2 + dy**2)
s = np.concatenate([[0], np.cumsum(ds)])

# 3. Cubic spline interpolation with fine sampling (0.03m intervals like optimal_path4)
s_fine = np.arange(0, s[-1], 0.03)
cs_x = CubicSpline(s, x)
cs_y = CubicSpline(s, y)
x_smooth = uniform_filter1d(cs_x(s_fine), size=16)
y_smooth = uniform_filter1d(cs_y(s_fine), size=16)

# 4. Compute yaw from tangent
dx_ds = cs_x(s_fine, 1)
dy_ds = cs_y(s_fine, 1)
yaw_smooth = np.arctan2(dy_ds, dx_ds)

# 5. Assign nearest node_id/edge_id by finding closest original point
smooth_node_ids = []
smooth_edge_ids = []
for sx, sy in zip(x_smooth, y_smooth):
    dists = (x - sx)**2 + (y - sy)**2
    idx = np.argmin(dists)
    smooth_node_ids.append(node_ids[idx])
    smooth_edge_ids.append(edge_ids[idx])

# 6. Save smoothed CSV
df_out = pd.DataFrame({
    'x': np.round(x_smooth, 6),
    'y': np.round(y_smooth, 6),
    'yaw': np.round(yaw_smooth, 6),
    'node_id': smooth_node_ids,
    'edge_id': smooth_edge_ids
})
df_out.to_csv('arena_path.csv', index=False)
print(f"Saved arena_path.csv: {len(df_out)} rows (was {len(df)} rows)")

# 7. Visualize
track_img = Image.open('bfmc_track2.png')
img_w, img_h = track_img.size

# Track coordinate system (from optimal_path4.png reference)
# bfmc_track2.png covers roughly x: [0, ~20.5], y: [0, ~14.5] in world coords
# Derive from image dimensions assuming known map extents
x_min, x_max = 0, 20.6
y_min, y_max = 0, 13.8

def world_to_pixel(wx, wy):
    px = (wx - x_min) / (x_max - x_min) * img_w
    py = (1 - (wy - y_min) / (y_max - y_min)) * img_h
    return px, py

fig, ax = plt.subplots(1, 1, figsize=(14, 10), facecolor='black')
ax.set_facecolor('black')
track_arr = np.array(track_img)
ax.imshow(track_arr, extent=[x_min, x_max, y_min, y_max], aspect='auto', cmap='gray', interpolation='bilinear')

# Path in green
ax.plot(x_smooth, y_smooth, color='lime', linewidth=1.5, label='smoothed path')

# Start point (magenta) and end point (yellow)
ax.plot(x_smooth[0], y_smooth[0], 'o', color='magenta', markersize=10, zorder=5,
        label=f'start (node {smooth_node_ids[0]})')
ax.plot(x_smooth[-1], y_smooth[-1], 'o', color='yellow', markersize=10, zorder=5,
        label=f'end (node {smooth_node_ids[-1]})')

ax.set_title(f'arena_path.csv | started {smooth_node_ids[0]}, stopped {smooth_node_ids[-1]} | rows {len(df_out)} | ~{s[-1]:.2f} m', color='white', fontsize=12)
ax.legend(loc='upper left', fontsize=8, facecolor='black', edgecolor='white', labelcolor='white')
ax.set_xlim(x_min, x_max)
ax.set_ylim(y_min, y_max)
ax.tick_params(colors='white')
for spine in ax.spines.values():
    spine.set_edgecolor('white')
plt.tight_layout()
plt.savefig('arena_path.png', dpi=150, bbox_inches='tight', facecolor='black')
print("Saved arena_path.png")
plt.show()
