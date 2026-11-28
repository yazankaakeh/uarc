#!/usr/bin/env python3
"""Fine-tune YOLO11n on the auto-labelled red_target dataset (SIMULATION data).

Run with the UARC venv (has ultralytics + CUDA torch):
  ~/uarc_ws/.venv/bin/python ~/uarc_ws/scripts/train_yolo.py [--epochs 40] [--imgsz 320]
Splits datasets/red_target into train/val by station (no frame of a validation station is seen
in training, so val measures generalisation to new viewpoints, not memorised neighbours),
trains from the COCO-pretrained yolo11n.pt, copies best weights to models/red_target_yolo11n.pt
and writes results/yolo_train/summary.json.
"""
import argparse
import glob
import json
import os
import random
import shutil

WS = os.path.expanduser('~/uarc_ws')
ap = argparse.ArgumentParser()
ap.add_argument('--data', default=f'{WS}/datasets/red_target')
ap.add_argument('--epochs', type=int, default=40)
ap.add_argument('--imgsz', type=int, default=320)
ap.add_argument('--batch', type=int, default=16)
ap.add_argument('--val_stations', default='2,6', help='station indices held out for validation')
ap.add_argument('--names', default='red_target', help='comma-separated class names (id order)')
ap.add_argument('--split', default='station', choices=['station', 'seed'],
                help='hold out whole stations (single-target set) or whole worlds/seeds (scene set)')
ap.add_argument('--val_seeds', default='3,8', help='seeds held out for validation (--split seed)')
ap.add_argument('--model_name', default='red_target_yolo11n.pt')
a = ap.parse_args()

imgs = sorted(glob.glob(f'{a.data}/images/*.jpg'))
assert imgs, f'no images in {a.data}/images (run dataset_collector first)'
val_st = set(a.val_stations.split(','))
split = {'train': [], 'val': []}
val_seeds = {f's{v}' for v in a.val_seeds.split(',')}
for p in imgs:
    if a.split == 'seed':
        key = os.path.basename(p).rsplit('_', 3)[-3]          # <tag>_s<seed>_<station>_<n>
        split['val' if key in val_seeds else 'train'].append(p)
    else:
        station = os.path.basename(p).rsplit('_', 2)[-2]
        split['val' if station in val_st else 'train'].append(p)
if not split['val']:                       # fallback: random 20 %
    random.seed(0)
    random.shuffle(imgs)
    k = max(1, len(imgs) // 5)
    split = {'val': imgs[:k], 'train': imgs[k:]}
root = f'{a.data}/split'
shutil.rmtree(root, ignore_errors=True)
for part, files in split.items():
    os.makedirs(f'{root}/{part}/images', exist_ok=True)
    os.makedirs(f'{root}/{part}/labels', exist_ok=True)
    for p in files:
        b = os.path.basename(p)[:-4]
        os.symlink(p, f'{root}/{part}/images/{b}.jpg')
        os.symlink(f'{a.data}/labels/{b}.txt', f'{root}/{part}/labels/{b}.txt')
pos = lambda fs: sum(os.path.getsize(f'{a.data}/labels/{os.path.basename(p)[:-4]}.txt') > 0 for p in fs)  # noqa: E731
print({k: f'{len(v)} images, {pos(v)} with target' for k, v in split.items()})
yaml = f'{root}/data.yaml'
with open(yaml, 'w') as f:
    f.write(f'path: {root}\ntrain: train/images\nval: val/images\nnames:\n' +
            ''.join(f'  {i}: {n}\n' for i, n in enumerate(a.names.split(','))))

from ultralytics import YOLO  # noqa: E402
model = YOLO(f'{WS}/models/yolo11n.pt')
out = f'{WS}/results/yolo_train' + ('' if a.names == 'red_target' else '_' + a.model_name[:-3])
r = model.train(data=yaml, epochs=a.epochs, imgsz=a.imgsz, batch=a.batch, device=0, project=out,
                name='red_target', exist_ok=True, seed=0, deterministic=True, verbose=False, plots=True)
best = f'{out}/red_target/weights/best.pt'
shutil.copy(best, f'{WS}/models/{a.model_name}')
m = YOLO(best).val(data=yaml, imgsz=a.imgsz, device=0, verbose=False)
summary = dict(train_images=len(split['train']), val_images=len(split['val']),
               train_pos=pos(split['train']), val_pos=pos(split['val']), epochs=a.epochs, imgsz=a.imgsz,
               precision=float(m.box.mp), recall=float(m.box.mr), mAP50=float(m.box.map50),
               mAP50_95=float(m.box.map), weights=f'{WS}/models/{a.model_name}',
               per_class_mAP50={n: float(v) for n, v in zip(a.names.split(','), m.box.ap50)})
os.makedirs(out, exist_ok=True)
json.dump(summary, open(f'{out}/summary.json', 'w'), indent=2)
print(json.dumps(summary, indent=2))
