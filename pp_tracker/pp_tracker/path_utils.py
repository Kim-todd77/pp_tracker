import math


def resample(points, ds):
    """점 간격이 일정하지 않은 경로를 호 길이 기준 ds 간격으로 다시 찍는다."""
    if len(points) < 2:
        return points

    new_points = [points[0]]
    dist_since_last = 0.0

    for i in range(1, len(points)):
        x0, y0 = points[i - 1]
        x1, y1 = points[i]
        seg = math.hypot(x1 - x0, y1 - y0)
        if seg == 0.0:
            continue

        # 이 구간 안에서 ds마다 점을 찍는다
        t = ds - dist_since_last
        while t <= seg:
            r = t / seg
            new_points.append((x0 + r * (x1 - x0), y0 + r * (y1 - y0)))
            t += ds
        dist_since_last = seg - (t - ds)

    # 마지막 점이 빠졌으면 추가
    if new_points[-1] != points[-1]:
        new_points.append(points[-1])
    return new_points


def make_line(length=3.0, ds=0.05):
    """원점에서 x축 방향으로 length만큼 가는 직선."""
    n = int(length / ds)
    return [(i * ds, 0.0) for i in range(n + 1)]


def make_circle(radius=1.0, ds=0.05):
    """원점에서 x축 방향으로 출발해 반시계로 한 바퀴 도는 원.
    중심은 로봇 왼쪽 (0, radius)."""
    d_theta = ds / radius                 # 호 길이 = R * dθ
    n = int(2.0 * math.pi / d_theta)
    points = []
    for i in range(n + 1):
        theta = -math.pi / 2 + i * d_theta    # -90도에서 시작하면 첫 점이 (0, 0)
        x = radius * math.cos(theta)
        y = radius + radius * math.sin(theta)
        points.append((x, y))
    return points


def make_figure8(size=1.5, ds=0.05):
    """원점을 지나는 8자 경로 (Lemniscate of Gerono).
    매개변수를 균일하게 나누면 점 간격이 들쭉날쭉해서 resample로 정리한다."""
    raw = []
    n = 2000                              # 일단 아주 촘촘하게 찍고
    for i in range(n + 1):
        t = 2.0 * math.pi * i / n
        x = size * math.sin(t)
        y = size * math.sin(t) * math.cos(t)
        raw.append((x, y))
    return resample(raw, ds)              # ds 간격으로 다시 찍기


if __name__ == '__main__':
    import matplotlib.pyplot as plt

    paths = {
        'line': make_line(),
        'circle': make_circle(),
        'figure8': make_figure8(),
    }

    fig, axes = plt.subplots(1, 3, figsize=(12, 4))
    for ax, (name, pts) in zip(axes, paths.items()):
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        ax.plot(xs, ys, '.', markersize=2)
        ax.plot(xs[0], ys[0], 'go', label='start')     # 시작점 초록
        ax.plot(xs[-1], ys[-1], 'rx', label='end')     # 끝점 빨강
        ax.set_title(f'{name} ({len(pts)} pts)')
        ax.axis('equal')
        ax.grid(True)
        ax.legend()

    plt.tight_layout()
    plt.savefig('paths.png')
    print('saved paths.png')
    plt.show()
