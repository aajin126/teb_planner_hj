import numpy as np
import matplotlib.pyplot as plt

def plot_distance_map(txt_file, cmap='plasma', vmin=None, vmax=None):
    # 1) 데이터 로드
    data = np.loadtxt(txt_file)

    # 2) 플롯 생성
    plt.figure(figsize=(6, 6))

    # 기본 거리 맵
    im = plt.imshow(data,
                    origin='lower',
                    interpolation='nearest',
                    cmap=cmap,
                    vmin=vmin,
                    vmax=vmax)

    # distance == 0인 부분 마스크
    mask_zero = (data == 0)
    if np.any(mask_zero):
        # 빨간색 덧씌우기
        plt.imshow(np.ma.masked_where(~mask_zero, mask_zero),
                   origin='lower',
                   interpolation='nearest',
                   cmap='Reds',
                   alpha=0.8)

    # 3) 기타 플롯 설정
    plt.colorbar(im, label='Distance [m]')
    plt.title(f'Distance Map: {txt_file}')
    plt.xlabel('grid x')
    plt.ylabel('grid y')
    plt.axis('equal')
    plt.tight_layout()
    plt.show()


if __name__ == '__main__':
    plot_distance_map('distance_map1754121063.txt', cmap='plasma')