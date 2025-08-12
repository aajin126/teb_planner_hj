import re
import matplotlib.pyplot as plt
import numpy as np

# CCD TEB 로그 텍스트
log_text = """
----- CCD TEB pose -----
 TEB pose idx : 0 -> poses = x: 1.71026 y: -0.339824 theta: -0.299962
----- CCD TEB pose -----
 TEB pose idx : 1 -> poses = x: 1.61462 y: -0.278753 theta: 2.56464
----- CCD TEB pose -----
 TEB pose idx : 2 -> poses = x: 2.025 y: -0.525 theta: -1.02589
----- CCD TEB pose -----
 TEB pose idx : 3 -> poses = x: 2.05201 y: -1.00588 theta: -1.35211
----- CCD TEB pose -----
 TEB pose idx : 4 -> poses = x: 2.04356 y: -1.07313 theta: -1.39033
"""

# 1) Start TEB pose만 추출
pattern = (
    r"Start TEB pose idx\s*:\s*(\d+)\s*-> poses = "
    r"x:\s*(-?\d+\.?\d*)\s*y:\s*(-?\d+\.?\d*)\s*theta:\s*(-?\d+\.?\d*)"
)
matches = re.findall(pattern, log_text)
# (idx, x, y, theta)로 변환
poses = [(int(i), float(x), float(y), float(th)) for i, x, y, th in matches]

# 2) idx=0일 때마다 새 궤적으로 분리
trajectories = []
current = []
for idx, x, y, theta in poses:
    if idx == 0 and current:
        trajectories.append(current)
        current = []
    current.append((idx, x, y, theta))
if current:
    trajectories.append(current)

# 3) 시각화
fig, ax = plt.subplots(figsize=(8, 8))
ax.set_aspect('equal')
ax.grid(True)

colors = ['blue', 'green', 'red', 'purple', 'orange']
for t_idx, traj in enumerate(trajectories):
    xs = [p[1] for p in traj]
    ys = [p[2] for p in traj]
    thetas = [p[3] for p in traj]
    ax.plot(xs, ys, marker='o', linestyle='--',
            color=colors[t_idx % len(colors)],
            label=f'Traj {t_idx}')
    for idx, x, y, theta in traj:
        ax.arrow(x, y,
                 0.1 * np.cos(theta),
                 0.1 * np.sin(theta),
                 head_width=0.03,
                 head_length=0.05,
                 fc=colors[t_idx % len(colors)],
                 ec=colors[t_idx % len(colors)])
        ax.text(x + 0.02, y + 0.02, str(idx), fontsize=10)

ax.set_title("CCD TEB Pose Visualization")
ax.set_xlabel("X")
ax.set_ylabel("Y")
ax.legend()
plt.tight_layout()
plt.show()
