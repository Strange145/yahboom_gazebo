#!/usr/bin/env python3
"""ЛР4: графики по журналу фильтра частиц (CSV из particle_filter_node.py).

  ros2 run yahboomcar_gazebo plot_mcl_log.py /ros2_ws/sim_ws/lr4_results/mcl.csv
Создаёт рядом PNG: траектории (эталон / MCL / одометрия) и ошибку во времени.
"""
import csv
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else '/ros2_ws/sim_ws/lr4_results/mcl.csv'
    with open(path) as f:
        rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]
    if not rows:
        sys.exit(f'В {path} нет данных: робот не двигался или фильтр не получал скан')

    col = lambda k: [r[k] for r in rows]  # noqa: E731
    t0 = rows[0]['t']
    t = [v - t0 for v in col('t')]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5.5))
    ax1.plot(col('gt_x'), col('gt_y'), 'g-', lw=2, label='Эталон (Gazebo)')
    ax1.plot(col('mcl_x'), col('mcl_y'), 'y--', lw=1.5, label='Фильтр частиц')
    ax1.plot(col('dr_x'), col('dr_y'), 'm:', lw=1.5, label='Одометрия с ошибкой')
    ax1.set_aspect('equal')
    ax1.set_xlabel('x, м')
    ax1.set_ylabel('y, м')
    ax1.set_title('Траектории в раме map')
    ax1.grid(True, alpha=0.3)
    ax1.legend()

    ax2.plot(t, col('mcl_err'), 'y-', label='Ошибка MCL, м')
    ax2.plot(t, col('dr_err'), 'm-', label='Ошибка одометрии, м')
    ax2.plot(t, col('std_xy'), 'b--', lw=1, label='Разброс частиц, м')
    ax2.set_xlabel('t, с')
    ax2.set_ylabel('м')
    ax2.set_title('Ошибка положения')
    ax2.grid(True, alpha=0.3)
    ax2.legend()

    fig.tight_layout()
    out = os.path.splitext(path)[0] + '.png'
    fig.savefig(out, dpi=120)

    n = len(rows)
    tail = rows[n // 2:]
    mean_err = sum(r['mcl_err'] for r in tail) / len(tail)
    print(f'Записей: {n}, длительность {t[-1]:.1f} с')
    print(f'Средняя ошибка MCL (вторая половина): {mean_err:.3f} м')
    print(f'Конечная ошибка: MCL {rows[-1]["mcl_err"]:.3f} м, одометрия {rows[-1]["dr_err"]:.3f} м')
    print(f'График: {out}')


if __name__ == '__main__':
    main()
