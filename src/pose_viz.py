import re
import cv2
import numpy as np

log_text = """
Pose idx 0 → Pose(i) = x: 0.219313 y: -0.19989 theta: 0.123811 | Pose(i+1) = x: 0.728491 y: -0.104843 theta: 0.245366
Pose idx 1 → Pose(i) = x: 0.728491 y: -0.104843 theta: 0.245366 | Pose(i+1) = x: 1.20306 y: -0.043392 theta: 0.0127464
Pose idx 2 → Pose(i) = x: 1.20306 y: -0.043392 theta: 0.0127464 | Pose(i+1) = x: 1.64666 y: -0.0633611 theta: -0.102235
Pose idx 3 → Pose(i) = x: 1.64666 y: -0.0633611 theta: -0.102235 | Pose(i+1) = x: 2.02473 y: -0.13813 theta: -0.289348
Pose idx 4 → Pose(i) = x: 2.02473 y: -0.13813 theta: -0.289348 | Pose(i+1) = x: 2.25003 y: -0.257423 theta: -1.86172
Pose idx 5 → Pose(i) = x: 2.25003 y: -0.257423 theta: -1.86172 | Pose(i+1) = x: 2.125 y: -0.675 theta: -0.785398
Pose idx 6 → Pose(i) = x: 2.125 y: -0.675 theta: -0.785398 | Pose(i+1) = x: 2.375 y: -0.675 theta: -2.15375
Pose idx 7 → Pose(i) = x: 2.375 y: -0.675 theta: -2.15375 | Pose(i+1) = x: 2.325 y: -0.775 theta: -2.83792
Pose idx 8 → Pose(i) = x: 2.325 y: -0.775 theta: -2.83792 | Pose(i+1) = x: 2.425 y: -0.975 theta: 2.76109
Pose idx 9 → Pose(i) = x: 2.425 y: -0.975 theta: 2.76109 | Pose(i+1) = x: 2.325 y: -0.825 theta: 2.30264
Pose idx 10 → Pose(i) = x: 2.325 y: -0.825 theta: 2.30264 | Pose(i+1) = x: 2.175 y: -0.725 theta: 1.84419
Pose idx 11 → Pose(i) = x: 2.175 y: -0.725 theta: 1.84419 | Pose(i+1) = x: 2.175 y: -0.875 theta: 0.927295
Pose idx 12 → Pose(i) = x: 2.175 y: -0.875 theta: 0.927295 | Pose(i+1) = x: 2.275 y: -0.625 theta: 2.43256
Pose idx 13 → Pose(i) = x: 2.275 y: -0.625 theta: 2.43256 | Pose(i+1) = x: 2.325 y: -0.675 theta: -2.34537
Pose idx 14 → Pose(i) = x: 2.325 y: -0.675 theta: -2.34537 | Pose(i+1) = x: 2.125 y: -0.675 theta: -1.95614
Pose idx 15 → Pose(i) = x: 2.125 y: -0.675 theta: -1.95614 | Pose(i+1) = x: 2.175 y: -0.875 theta: -1.76152
Pose idx 16 → Pose(i) = x: 2.175 y: -0.875 theta: -1.76152 | Pose(i+1) = x: 2.07642 y: -1.07635 theta: -1.5669
"""

# 파싱
pattern = r"x:\s*(-?\d+\.?\d*)\s*y:\s*(-?\d+\.?\d*)\s*theta:\s*(-?\d+\.?\d*)"
matches = re.findall(pattern, log_text)
poses = [(float(x), float(y), float(theta)) for x, y, theta in matches]

# 좌표 범위 계산
xs = [p[0] for p in poses]
ys = [p[1] for p in poses]
min_x, max_x = min(xs), max(xs)
min_y, max_y = min(ys), max(ys)

# 스케일 및 보정 설정
img_size = 800
padding = 3.0
scale = img_size / (max(max_x - min_x, max_y - min_y) + 2 * padding)

def world_to_img(x, y):
    ix = int((x - min_x + padding) * scale)
    iy = int((max_y - y + padding) * scale)
    return (ix, iy)

# 이미지 초기화
img = np.ones((img_size, img_size, 3), dtype=np.uint8) * 255

# 그리기
for i in range(0, len(poses), 2):
    x0, y0, _ = poses[i]
    x1, y1, _ = poses[i+1]
    pt1 = world_to_img(x0, y0)
    pt2 = world_to_img(x1, y1)
    cv2.arrowedLine(img, pt1, pt2, (255, 0, 0), 2, tipLength=0.2)
    cv2.circle(img, pt1, 4, (0, 0, 255), -1)
    cv2.putText(img, f"{i//2}", (pt1[0]+5, pt1[1]-5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,0,0), 1)

# 마지막 포인트 원 표시
x_last, y_last, _ = poses[-1]
pt_last = world_to_img(x_last, y_last)
cv2.circle(img, pt_last, 4, (0, 255, 0), -1)

# 결과 보기
cv2.imshow("Pose Arrows (TEB)", img)
cv2.waitKey(0)
cv2.destroyAllWindows()
