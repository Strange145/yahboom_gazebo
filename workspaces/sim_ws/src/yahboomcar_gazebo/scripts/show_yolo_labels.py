#!/usr/bin/env python3
import sys, glob, os, cv2, numpy as np
"""ЛР2: рисует рамки разметки поверх кадров датасета (проверка автоматической разметки).

  ros2 run yahboomcar_gazebo show_yolo_labels.py <папка датасета> <выходной PNG>
"""
d = sys.argv[1]; out = sys.argv[2]; names = ['Markup', 'stop', 'speed', 'ped_sign', 'works', 'light', 'ped', 'zebra']
cols = [(0,200,0),(0,0,255),(255,0,0),(255,128,0),(0,128,255),(0,255,255),(255,0,255),(255,255,0)]
tiles = []
for lab in sorted(glob.glob(f'{d}/labels/*/*.txt')):
    rows = [l.split() for l in open(lab)]
    if not any(r[0] != '0' for r in rows): continue
    img = cv2.imread(lab.replace('labels', 'images').replace('.txt', '.jpg')); H, W = img.shape[:2]
    for r in rows:
        c = int(r[0]); x, y, w, h = [float(v) for v in r[1:]]
        p1 = (int((x-w/2)*W), int((y-h/2)*H)); p2 = (int((x+w/2)*W), int((y+h/2)*H))
        cv2.rectangle(img, p1, p2, cols[c], 1)
        if c: cv2.putText(img, names[c], (p1[0], max(p1[1]-2, 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.35, cols[c], 1)
    tiles.append(img)
    if len(tiles) == 8: break
rows = [np.hstack(tiles[i:i+4]) for i in range(0, len(tiles), 4) if len(tiles[i:i+4]) == 4]
cv2.imwrite(out, np.vstack(rows)); print(len(tiles))
