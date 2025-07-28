import matplotlib.pyplot as plt
import numpy as np
import re
import imageio
import os

def parse_teb_poses(filename):
    with open(filename, 'r') as f:
        lines = f.readlines()

    cycles = []
    current_cycle = {'initial': [], 'modified': [], 'final': []}
    current_section = None

    for line in lines:
        if '----- Initial TEB pose -----' in line:
            if current_section == 'final' and (current_cycle['initial'] and current_cycle['final']):
                cycles.append(current_cycle)
                current_cycle = {'initial': [], 'modified': [], 'final': []}
            current_section = 'initial'
        elif '----- Modified TEB pose -----' in line:
            current_section = 'modified'
        elif '----- Final TEB pose -----' in line:
            current_section = 'final'
        elif 'poses = x:' in line and current_section:
            match = re.search(r'x:\s*([-0-9.]+)\s*y:\s*([-0-9.]+)\s*theta:\s*([-0-9.]+)', line)
            if match:
                x, y, theta = map(float, match.groups())
                current_cycle[current_section].append((x, y, theta))

    if current_cycle['initial'] and current_cycle['final']:
        cycles.append(current_cycle)

    return cycles

def plot_arrow(x, y, theta, color):
    length = 0.1
    dx = length * np.cos(theta)
    dy = length * np.sin(theta)
    plt.arrow(x, y, dx, dy, head_width=0.01, head_length=0.01, fc=color, ec=color, linewidth=1)

def plot_step(cycle, stage, index, step_idx, output_dir):
    plt.figure(figsize=(8, 7))

    if stage >= 1:
        xs, ys, thetas = zip(*cycle['initial'])
        plt.plot(xs, ys, 'bo-', label='Initial Pose')
        for x, y, theta in zip(xs, ys, thetas):
            plot_arrow(x, y, theta, 'blue')

    if stage >= 2 and cycle['modified']:
        xs, ys, thetas = zip(*cycle['modified'])
        plt.plot(xs, ys, 'g^-', label='Modified Pose')
        for x, y, theta in zip(xs, ys, thetas):
            plot_arrow(x, y, theta, 'green')

    if stage >= 3:
        xs, ys, thetas = zip(*cycle['final'])
        plt.plot(xs, ys, 'rs-', label='Final Pose')
        for x, y, theta in zip(xs, ys, thetas):
            plot_arrow(x, y, theta, 'red')

    plt.xlabel('X')
    plt.ylabel('Y')
    plt.title(f'Cycle {index+1} - Step {step_idx+1}')
    plt.legend()
    plt.grid(True)
    plt.axis('equal')

    filename = os.path.join(output_dir, f'cycle_{index:03d}_step_{step_idx:02d}.png')
    plt.savefig(filename)
    plt.close()
    print(f"✅ Saved: {filename}")
    return filename

def generate_staged_gif(cycles, gif_filename='teb_staged_cycles.gif', duration=1.2):
    output_dir = 'frames'
    os.makedirs(output_dir, exist_ok=True)
    frame_paths = []

    for i, cycle in enumerate(cycles):
        frame_paths.append(plot_step(cycle, stage=1, index=i, step_idx=0, output_dir=output_dir))
        if cycle['modified']:
            frame_paths.append(plot_step(cycle, stage=2, index=i, step_idx=1, output_dir=output_dir))
        frame_paths.append(plot_step(cycle, stage=3, index=i, step_idx=2, output_dir=output_dir))

    images = [imageio.imread(path) for path in frame_paths]
    imageio.mimsave(gif_filename, images, duration=duration)
    print(f"GIF saved: {gif_filename} ({len(images)} frames)")
    print(f"All frames saved in: {output_dir}/")

# 실행 예시
filename = 'bisection_log.txt'
cycles = parse_teb_poses(filename)
generate_staged_gif(cycles, duration=1.2)
