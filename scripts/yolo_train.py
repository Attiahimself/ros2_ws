#!/usr/bin/env python3
"""Stage 3: fine-tune YOLOv8n on one Stage 2 dataset (single class "suv"). Runs in ~/venvs/yolo_eval.

Usage: yolo_train.py <dataset_dir> <run_name> <seed> <batch> [--probe]
Fixed settings for every run (owner, 2026-10-06): start from yolov8n.pt (COCO), imgsz 1280, single class,
100 epochs, patience 20, flipud 0 (no vertical flip), every other hyperparameter and augmentation at the
ultralytics default (recorded in <run>/args.yaml by ultralytics). Validation during training uses the
dataset's val split only; ultralytics keeps best.pt by val fitness (0.1 mAP50 + 0.9 mAP50-95).
--probe: 1 epoch on 10 % of train plus the full val pass (ultralytics validates at 2 x batch), to measure
peak GPU memory before choosing the batch; writes into <project>/probe_<run_name>.
Writes <project>/<run_name>/train_info.json: settings, wall-clock training time, epochs trained, peak GPU
memory reserved by this process. Exits non-zero if ultralytics' CUDA-OOM retry changed the batch (batch 16
at imgsz 1280 does not fit the 8 GB RTX 4060: the probe ran out of memory and was retried at 8).
"""
import json, os, sys, time
import torch
from ultralytics import YOLO

WEIGHTS = os.path.expanduser('~/thesis_data/yolo_offline/yolov8n.pt')
PROJECT = os.environ.get('YOLO_PROJECT') or os.path.expanduser('~/thesis_data/yolo_train/runs')  # YOLO_PROJECT: other runs dir (2026-10-20)
FIXED = dict(imgsz=1280, epochs=100, patience=20, single_cls=True, flipud=0.0, device=0, plots=True, exist_ok=False)


def main():
    data, name, seed, batch = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
    probe = '--probe' in sys.argv
    cfg = dict(FIXED, data=os.path.join(data, 'data.yaml'), seed=seed, batch=batch, project=PROJECT,
               name=f'probe_{name}' if probe else name)
    if probe:
        cfg.update(epochs=1, fraction=0.1)
    torch.cuda.reset_peak_memory_stats()
    t0 = time.time()
    model = YOLO(WEIGHTS)
    model.train(**cfg)
    dt = time.time() - t0
    tr = model.trainer
    eff = int(tr.args.batch)  # ultralytics silently halves the batch and retries after a CUDA OOM
    info = dict(cfg, weights=WEIGHTS, effective_batch=eff, probe=probe, wall_s=round(dt, 1), epochs_trained=tr.epoch + 1,
                best_fitness=None if tr.best_fitness is None else float(tr.best_fitness),
                peak_mem_reserved_gib=round(torch.cuda.max_memory_reserved() / 2 ** 30, 3),
                peak_mem_allocated_gib=round(torch.cuda.max_memory_allocated() / 2 ** 30, 3),
                gpu=torch.cuda.get_device_name(0),
                gpu_total_gib=round(torch.cuda.get_device_properties(0).total_memory / 2 ** 30, 3),
                save_dir=str(tr.save_dir))
    with open(os.path.join(tr.save_dir, 'train_info.json'), 'w') as fh:
        json.dump(info, fh, indent=1)
    print('TRAIN_INFO', json.dumps(info))
    if eff != batch:
        sys.exit(f'effective batch {eff} != requested {batch} (CUDA OOM retry): run not usable')


if __name__ == '__main__':
    main()
