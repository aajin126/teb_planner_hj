import numpy as np
import matplotlib.pyplot as plt

def plot_costmap_filtered(txt_file):
    # 1. 데이터 로드
    data = np.loadtxt(txt_file, dtype=int)

    # 2. 마스크 생성
    mask_zero = (data == 0)
    mask_obstacle = (data >= 240)
    mask_ignore = ~(mask_zero | mask_obstacle)

    # 3. 플롯 초기화
    plt.figure(figsize=(6, 6))

    # 4. 바탕 (무시된 값들을 희미하게 표시)
    base = np.full_like(data, np.nan, dtype=float)
    base[~mask_ignore] = 0
    plt.imshow(base, cmap='gray', origin='lower', interpolation='nearest', alpha=0.05)

    # 5. cost == 0 → 파란색
    if np.any(mask_zero):
        plt.imshow(np.ma.masked_where(~mask_zero, data), cmap='Blues',
                   origin='lower', alpha=0.2, interpolation='nearest')

    # 6. cost 240~255 → hot 컬러맵 (정규화 없이 표시)
    if np.any(mask_obstacle):
        values = np.ma.masked_where(~mask_obstacle, data)
        plt.imshow(values, cmap='hot', origin='lower', alpha=0.9,
                   interpolation='nearest', vmin=240, vmax=255)

    # 7. 마무리
    plt.title(f'Costmap Highlighted ({txt_file})')
    plt.xlabel('Grid X')
    plt.ylabel('Grid Y')
    plt.axis('equal')
    plt.colorbar(label='Cost Value (240–255)')
    plt.tight_layout()
    plt.show()


if __name__ == '__main__':
    plot_costmap_filtered('costmap_data.txt')
