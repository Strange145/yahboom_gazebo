#!/usr/bin/env python3
"""ЛР5: рисунок и показатели по журналам route.csv и objects.csv.

  ros2 run yahboomcar_gazebo plot_lr5.py /ros2_ws/sim_ws/lr5_results /ros2_ws/sim_ws/maps/lr4_map.yaml
Создаёт lr5.png: карта, маршрут, траектория робота, найденные (кружки) и истинные (крестики) объекты.
"""
import csv
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

COLORS = {'stop': '#d62728', 'speed_limit': '#1f4fd6', 'pedestrian_crossing': '#00b2d6',
          'road_works': '#ff8000', 'traffic_light': '#e0c000', 'pedestrian': '#c000c0'}


def read_csv(path):
    if not os.path.exists(path):
        return []
    with open(path) as f:
        return list(csv.DictReader(f))


def draw_map(ax, yaml_path):
    import yaml
    from PIL import Image
    with open(yaml_path) as f:
        meta = yaml.safe_load(f)
    img = Image.open(os.path.join(os.path.dirname(yaml_path), meta['image']))
    res = meta['resolution']
    ox, oy = meta['origin'][0], meta['origin'][1]
    ax.imshow(img, cmap='gray', extent=(ox, ox + img.size[0] * res, oy, oy + img.size[1] * res))


def main():
    out_dir = sys.argv[1] if len(sys.argv) > 1 else '/ros2_ws/sim_ws/lr5_results'
    map_yaml = sys.argv[2] if len(sys.argv) > 2 else '/ros2_ws/sim_ws/maps/lr4_map.yaml'
    route = [r for r in read_csv(os.path.join(out_dir, 'route.csv')) if r['cross_track'] != 'nan']
    objects = read_csv(os.path.join(out_dir, 'objects.csv'))

    fig, ax = plt.subplots(figsize=(8.4, 6.4))
    if os.path.exists(map_yaml):
        draw_map(ax, map_yaml)
    plan_csv = os.path.join(out_dir, 'route_plan.csv')
    if os.path.exists(plan_csv):
        plan = read_csv(plan_csv)
        ax.plot([float(r['x']) for r in plan], [float(r['y']) for r in plan], 'o--', color='0.45',
                lw=1, ms=4, label='заданный маршрут')
    if route:
        ax.plot([float(r['x']) for r in route], [float(r['y']) for r in route], '-', color='#2ca02c',
                lw=1.5, label='траектория робота (MCL)')
        drive = [r for r in route if r['state'].startswith('drive')]
        cte = [abs(float(r['cross_track'])) for r in drive]
        if drive:
            # время и путь - только пока робот едет (без ожидания и стоянки в конце)
            dt = float(drive[-1]['t']) - float(drive[0]['t'])
            # путь считаем по точкам через 5 см, чтобы не накапливать дрожание оценки MCL
            length, px, py = 0.0, float(drive[0]['x']), float(drive[0]['y'])
            for r in drive:
                d = math.hypot(float(r['x']) - px, float(r['y']) - py)
                if d >= 0.05:
                    length += d
                    px, py = float(r['x']), float(r['y'])
            print(f'Время движения: {dt:.1f} с (время симуляции), путь: {length:.2f} м')
        if cte:
            rms = math.sqrt(sum(c * c for c in cte) / len(cte))
            print(f'Отклонение от маршрута: среднее {sum(cte) / len(cte) * 100:.1f} см, '
                  f'СКО {rms * 100:.1f} см, максимум {max(cte) * 100:.1f} см')
        print(f'Последнее состояние: {route[-1]["state"]}')
    for o in objects:
        c = COLORS.get(o['class'], 'k')
        x, y = float(o['x']), float(o['y'])
        ax.plot(x, y, 'o', color=c, ms=8, mec='k')
        if o['true_x'] != 'nan':
            tx, ty = float(o['true_x']), float(o['true_y'])
            ax.plot(tx, ty, 'x', color=c, ms=9, mew=2)
            ax.plot([x, tx], [y, ty], ':', color=c)
        print(f'{o["class"]:20s} ({x:+.2f}, {y:+.2f})  наблюдений {o["hits"]:>3}  '
              f'истинный {o["true_model"] or "-":18s} ошибка {float(o["error_m"]) * 100:.0f} см  [{o.get("votes", "")}]')
    if objects:
        errs = [float(o['error_m']) for o in objects if o['error_m'] != 'nan']
        if errs:
            print(f'Найдено объектов: {len(objects)}, средняя ошибка положения {sum(errs) / len(errs) * 100:.0f} см')
    ax.plot([], [], 'ko', label='найденный объект')
    ax.plot([], [], 'kx', label='истинное положение')
    ax.set_aspect('equal')
    ax.set_xlabel('x, м')
    ax.set_ylabel('y, м')
    ax.legend(loc='upper right', fontsize=8)
    ax.set_title('ЛР5: маршрут и объекты на карте')
    fig.tight_layout()
    png = os.path.join(out_dir, 'lr5.png')
    fig.savefig(png, dpi=110)
    print(f'Рисунок: {png}')


if __name__ == '__main__':
    main()
