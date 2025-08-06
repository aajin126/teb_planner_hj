import re
import numpy as np
import matplotlib.pyplot as plt

# 1) 파일 읽기
with open('bisection_log.txt', 'r') as f:
    lines = f.readlines()

# 2) 정규표현식 정의
init_re   = re.compile(r'TEB pose idx : \d+ -> poses = x:\s*([-\d\.]+)\s*y:\s*([-\d\.]+)\s*theta:\s*([-\d\.]+)')
tminus_re = re.compile(r'T-1 TEB pose\s*:\s*([-\d\.]+),\s*([-\d\.]+)')
orig_re   = re.compile(r'Original TEB pose\s*:\s*([-\d\.]+),\s*([-\d\.]+)')
tplus_re  = re.compile(r'T\+1 TEB pose\s*:\s*([-\d\.]+),\s*([-\d\.]+)')
upd_re    = re.compile(r'updated TEB pose\s*:\s*([-\d\.]+),\s*([-\d\.]+)')

# 3) 파싱
initial_poses = []
blocks = []
current = {}

for line in lines:
    m = init_re.search(line)
    if m:
        x, y, theta = map(float, m.groups())
        initial_poses.append((x, y, theta))
        continue

    m = tminus_re.search(line)
    if m:
        current = {'t_minus': tuple(map(float, m.groups()))}
        continue

    m = orig_re.search(line)
    if m:
        current['orig'] = tuple(map(float, m.groups()))
        continue

    m = tplus_re.search(line)
    if m:
        current['t_plus'] = tuple(map(float, m.groups()))
        continue

    m = upd_re.search(line)
    if m:
        current['updated'] = tuple(map(float, m.groups()))
        blocks.append(current)
        current = {}
        continue

print(f"Parsed {len(initial_poses)} initial poses, {len(blocks)} blocks")

# 4) 누적된 updated 점을 담을 리스트
updated_pts = []

# 5) 각 블록마다 별도 그림 생성 (이전 iteration의 updated도 남음)
for idx, blk in enumerate(blocks, start=1):
    # (1) 이번 블록의 updated를 누적
    updated_pts.append(blk['updated'])

    fig, ax = plt.subplots(figsize=(6,6))

    # (2) 모든 Initial TEB pose: 빨간 화살표 (레이블은 한 번만)
    for x0, y0, theta in initial_poses:
        dx = 0.2 * np.cos(theta)
        dy = 0.2 * np.sin(theta)
        ax.arrow(x0, y0, dx, dy,
                 head_width=0.05, head_length=0.1,
                 fc='red', ec='red',
                 label='Initial TEB pose' if idx==1 else "")

    # (3) T-1→T+1 파란 선
    tm = blk['t_minus']
    tp = blk['t_plus']
    ax.plot([tm[0], tp[0]], [tm[1], tp[1]],
            marker='o', color='blue',
            label='T-1→T+1' if idx==1 else "")

    # (4) Original 초록점
    orig = blk['orig']
    ax.scatter(*orig, color='green',
               label='Original TEB pose' if idx==1 else "")

    # (5) 누적된 updated 보라점
    xs, ys = zip(*updated_pts)
    ax.scatter(xs, ys, color='purple',
               label='updated TEB pose' if idx==1 else "")

    # (6) 레이블/범례/제목
    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_aspect('equal', adjustable='box')
    if idx == 1:
        ax.legend(loc='best')
    ax.set_title(f'Block #{idx}')

    plt.tight_layout()
    plt.show()

    # — 필요하면 아래처럼 저장하거나 반복 횟수를 제한하세요
    # plt.savefig(f'block_{idx}.png')
    # if idx >= 50: break
