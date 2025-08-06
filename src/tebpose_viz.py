import re
import cv2
import numpy as np

# 로그 문자열
log_text = """
----- Initial TEB pose -----
TEB pose idx : 0 -> poses = x: 1.33394 y: -0.39524 theta: -0.234544
----- Initial TEB pose -----
TEB pose idx : 1 -> poses = x: 1.6173 y: -0.423745 theta: 0.0268624
----- Initial TEB pose -----
TEB pose idx : 2 -> poses = x: 2.019 y: -0.522664 theta: -0.512753
----- Initial TEB pose -----
TEB pose idx : 3 -> poses = x: 2.01816 y: -0.522197 theta: -0.900223
----- Initial TEB pose -----
TEB pose idx : 4 -> poses = x: 2.13572 y: -0.765609 theta: -1.33813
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
img_size = 1000
padding = 5.0  # 패딩 증가
scale = img_size / (max(max_x - min_x, max_y - min_y) + 2 * padding)

def world_to_img(x, y):
    ix = int((x - min_x + padding) * scale)
    iy = int((max_y - y + padding) * scale)
    return (ix, iy)

# 이미지 초기화
img = np.ones((img_size, img_size, 3), dtype=np.uint8) * 255

# 그리기
for i in range(len(poses) - 1):
    x0, y0, _ = poses[i]
    x1, y1, _ = poses[i + 1]
    pt1 = world_to_img(x0, y0)
    pt2 = world_to_img(x1, y1)
    cv2.arrowedLine(img, pt1, pt2, (255, 0, 0), 2, tipLength=0.2)
    cv2.circle(img, pt1, 4, (0, 0, 255), -1)
    cv2.putText(img, f"{i}", (pt1[0]+5, pt1[1]-5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,0,0), 1)

# 마지막 포인트 원 표시
x_last, y_last, _ = poses[-1]
pt_last = world_to_img(x_last, y_last)
cv2.circle(img, pt_last, 4, (0, 255, 0), -1)
cv2.putText(img, f"{len(poses)-1}", (pt_last[0]+5, pt_last[1]-5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,0,0), 1)

# 결과 보기
cv2.imshow("TEB Pose Visualization", img)
cv2.waitKey(0)
cv2.destroyAllWindows()
