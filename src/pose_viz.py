import re
import matplotlib.pyplot as plt
import numpy as np

log_text = """
Pose idx 0 → Pose(i) = x: 1.62974 y: -0.502441 theta: 2.25872 | Pose(i+1) = x: 1.525 y: -0.375 theta: 0
Pose idx 1 → Pose(i) = x: 1.525 y: -0.375 theta: 0 | Pose(i+1) = x: 1.525 y: -0.375 theta: 0
Pose idx 2 → Pose(i) = x: 1.525 y: -0.375 theta: 0 | Pose(i+1) = x: 1.525 y: -0.375 theta: -1.4289
Pose idx 3 → Pose(i) = x: 1.525 y: -0.375 theta: -1.4289 | Pose(i+1) = x: 1.575 y: -0.725 theta: -0.321751
Pose idx 4 → Pose(i) = x: 1.575 y: -0.725 theta: -0.321751 | Pose(i+1) = x: 2.025 y: -0.875 theta: -1.5708
Pose idx 5 → Pose(i) = x: 2.025 y: -0.875 theta: -1.5708 | Pose(i+1) = x: 2.025 y: -1.025 theta: -1.5708
Pose idx 6 → Pose(i) = x: 2.025 y: -1.025 theta: -1.5708 | Pose(i+1) = x: 2.025 y: -1.175 theta: -1.58288
Pose idx 7 → Pose(i) = x: 2.025 y: -1.175 theta: -1.58288 | Pose(i+1) = x: 2.02142 y: -1.47146 theta: -1.14888
Pose idx 8 → Pose(i) = x: 2.02142 y: -1.47146 theta: -1.14888 | Pose(i+1) = x: 2.225 y: -1.925 theta: -0.502646
Pose idx 9 → Pose(i) = x: 2.225 y: -1.925 theta: -0.502646 | Pose(i+1) = x: 2.66834 y: -2.16872 theta: -0.665292
Pose idx 10 → Pose(i) = x: 2.66834 y: -2.16872 theta: -0.665292 | Pose(i+1) = x: 2.81488 y: -2.30663 theta: -0.833661
"""

# Pose 추출
pattern = r"x:\s*(-?\d+\.?\d*)\s*y:\s*(-?\d+\.?\d*)\s*theta:\s*(-?\d+\.?\d*)"
matches = re.findall(pattern, log_text)
poses = [(float(x), float(y), float(theta)) for x, y, theta in matches]

# 시각화
fig, ax = plt.subplots(figsize=(10, 10))
ax.set_aspect('equal')
ax.grid(True)

# 전체 라인 및 포즈 화살표 그리기
for i in range(0, len(poses) - 1, 2):
  x0, y0, _ = poses[i]
  x1, y1, _ = poses[i + 1]

  # 선 연결
  ax.plot([x0, x1], [y0, y1], 'b--')

  # 화살표 (방향)
  ax.arrow(x0, y0, x1 - x0, y1 - y0,
           head_width=0.02, head_length=0.03,
           fc='blue', ec='blue', length_includes_head=True)

  # 포인트 및 텍스트
  ax.plot(x0, y0, 'ro')
  ax.text(x0 + 0.01, y0 + 0.01, str(i // 2), fontsize=9, color='black')

# 마지막 점 표시
x_last, y_last, _ = poses[-1]
ax.plot(x_last, y_last, 'go')
ax.text(x_last + 0.01, y_last + 0.01, str((len(poses) - 1) // 2), fontsize=9, color='black')

# 라벨 및 타이틀
ax.set_title("Final TEB Pose")
ax.set_xlabel("X")
ax.set_ylabel("Y")
plt.tight_layout()
plt.show()
