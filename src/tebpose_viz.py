import re
import matplotlib.pyplot as plt
import numpy as np

# 원본 로그 텍스트
log_text = """
----- Modified TEB pose -----
TEB pose idx : 0 -> poses = x: 1.62974 y: -0.502441 theta: -1.81195
----- Modified TEB pose -----
TEB pose idx : 1 -> poses = x: 1.575 y: -0.725 theta: -1.03182
----- Modified TEB pose -----
TEB pose idx : 2 -> poses = x: 2.02142 y: -1.47146 theta: -0.981574
----- Modified TEB pose -----
TEB pose idx : 3 -> poses = x: 2.66834 y: -2.16872 theta: -0.665292
----- Modified TEB pose -----
TEB pose idx : 4 -> poses = x: 2.81488 y: -2.30663 theta: -0.833661
"""

# 파싱
pattern = r"x:\s*(-?\d+\.?\d*)\s*y:\s*(-?\d+\.?\d*)\s*theta:\s*(-?\d+\.?\d*)"
matches = re.findall(pattern, log_text)
poses = [(float(x), float(y), float(theta)) for x, y, theta in matches]

# 시각화
fig, ax = plt.subplots(figsize=(10, 10))
ax.set_aspect('equal')
ax.grid(True)

for i, (x, y, theta) in enumerate(poses):
    ax.plot(x, y, 'bo')
    ax.arrow(x, y, 0.1 * np.cos(theta), 0.1 * np.sin(theta),
             head_width=0.03, head_length=0.05, fc='blue', ec='blue')
    ax.text(x + 0.02, y + 0.02, str(i), fontsize=10, color='black')

# 경로 선 연결
xs = [p[0] for p in poses]
ys = [p[1] for p in poses]
ax.plot(xs, ys, 'r--', linewidth=1)

ax.set_title("TEB Pose Visualization")
ax.set_xlabel("X")
ax.set_ylabel("Y")
plt.tight_layout()
plt.show()
