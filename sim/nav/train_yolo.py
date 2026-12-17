"""Train a detector for this scene, and record what it actually measured.

The weights are a build artefact (``*.pt`` is gitignored), so what gets
committed is *this file* plus the JSON record it writes: the exact command, the
environment it ran in, the epochs/imgsz, the wall-clock time, and the metrics
the validator produced. A number typed into a docstring is not reproducible; a
``train_run.json`` written by the run that produced the weights is.

    .venv-vision/bin/python sim/nav/train_yolo.py \
        --data sim/datasets/home/data.yaml --epochs 100 --imgsz 640

Run it with the interpreter that has Ultralytics: ``.venv-vision``. Every entry
in the printed table was read back from the run's own ``results.csv`` or from a
fresh ``model.val()`` at the end of training - nothing here is estimated.

One GPU rule from the report (Section VI-B): a resident 27B prose model leaves
under 1 GB free and CUDA work then fails to allocate. This refuses to start in
that state rather than letting the run die 40 minutes in.
"""

import argparse
import json
import os
import platform
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))


def _git_rev():
    try:
        return subprocess.check_output(
            ['git', '-C', REPO, 'rev-parse', '--short', 'HEAD'],
            stderr=subprocess.DEVNULL).decode().strip()
    except Exception:
        return None


def _free_mib():
    """Free memory on CUDA device 0, or None when CUDA is not available."""
    try:
        import torch
    except ImportError:
        return None
    if not torch.cuda.is_available():
        return None
    free, _total = torch.cuda.mem_get_info(0)
    return free // (1024 * 1024)


def _read_results_csv(path):
    """Rows of Ultralytics' ``results.csv`` as dicts, keys stripped."""
    if not os.path.exists(path):
        return []
    with open(path) as f:
        header = [h.strip() for h in f.readline().split(',')]
        rows = []
        for line in f:
            vals = [v.strip() for v in line.rstrip('\n').split(',')]
            if len(vals) != len(header):
                continue
            rows.append(dict(zip(header, vals)))
    return rows


def _num(row, key):
    try:
        return float(row[key])
    except (KeyError, ValueError, TypeError):
        return None


def train(data, model, epochs, imgsz, batch, device, project, name,
          patience=0, workers=8, seed=0, exist_ok=False):
    """Run one training job; returns the record dict (also written to JSON)."""
    import ultralytics
    import torch
    from ultralytics import YOLO

    started = time.time()
    yolo = YOLO(model)
    results = yolo.train(
        data=data, epochs=epochs, imgsz=imgsz, batch=batch, device=device,
        project=project, name=name, patience=patience, workers=workers,
        seed=seed, exist_ok=exist_ok,
        # Deterministic where torch allows: this is a measurement.
        deterministic=True)
    wall = time.time() - started

    run_dir = str(results.save_dir)
    best = os.path.join(run_dir, 'weights', 'best.pt')
    rows = _read_results_csv(os.path.join(run_dir, 'results.csv'))
    last = rows[-1] if rows else {}

    # Read the metrics with an independent validation pass, so the record does
    # not depend on how train() shaped its return value.
    val = YOLO(best).val(data=data, imgsz=imgsz, device=device,
                         project=project, name=name + '_val', exist_ok=True)
    per_class = {}
    maps = getattr(val.box, 'maps', None)
    names = val.names
    names = list(names.values()) if isinstance(names, dict) else list(names)
    if maps is not None:
        for i, class_name in enumerate(names):
            if i < len(maps):
                per_class[str(class_name)] = round(float(maps[i]), 4)

    record = dict(
        trained_at=time.strftime('%Y-%m-%dT%H:%M:%S'),
        git_rev=_git_rev(),
        python=platform.python_version(),
        torch=torch.__version__,
        ultralytics=ultralytics.__version__,
        device=str(device),
        cuda_available=bool(torch.cuda.is_available()),
        gpu=(torch.cuda.get_device_name(0)
             if torch.cuda.is_available() else None),
        model=model, data=os.path.abspath(data),
        epochs=epochs, imgsz=imgsz, batch=batch, seed=seed,
        wall_clock_s=round(wall, 1),
        wall_clock_h=round(wall / 3600.0, 2),
        epochs_completed=len(rows),
        final_epoch=dict(
            train_box_loss=_num(last, 'train/box_loss'),
            train_cls_loss=_num(last, 'train/cls_loss'),
            train_dfl_loss=_num(last, 'train/dfl_loss'),
        ),
        val=dict(
            precision=float(val.box.mp), recall=float(val.box.mr),
            map50=float(val.box.map50), map50_95=float(val.box.map),
            per_class_map50_95=per_class,
        ),
        run_dir=run_dir,
        best_weights=best,
        best_weights_bytes=(os.path.getsize(best)
                            if os.path.exists(best) else None),
    )
    return record


def _main(argv):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--data', default=os.path.join(
        REPO, 'sim', 'datasets', 'home', 'data.yaml'))
    ap.add_argument('--model', default='yolo26n.pt',
                    help='starting checkpoint (stock, or a previous run)')
    ap.add_argument('--epochs', type=int, default=100)
    ap.add_argument('--imgsz', type=int, default=640)
    ap.add_argument('--batch', type=int, default=16)
    ap.add_argument('--device', default='0')
    ap.add_argument('--project', default=os.path.join(REPO, 'sim',
                                                      'datasets', 'runs'))
    ap.add_argument('--name', default='home_yolo')
    ap.add_argument('--patience', type=int, default=0,
                    help='early-stop patience (0 = train the full schedule)')
    ap.add_argument('--workers', type=int, default=8)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--record', help='where to write the JSON record '
                                     '(default: beside the run)')
    ap.add_argument('--out-weights', help='also copy best.pt here')
    ap.add_argument('--dry-run', action='store_true',
                    help='print the resolved command and exit')
    args = ap.parse_args(argv)

    if not os.path.exists(args.data):
        print('no dataset at %s - generate it with sim/nav/gen_dataset.py'
              % args.data)
        return 2

    cmd = ('yolo train data=%s model=%s epochs=%d imgsz=%d batch=%d '
           'device=%s project=%s name=%s patience=%d workers=%d seed=%d'
           % (args.data, args.model, args.epochs, args.imgsz, args.batch,
              args.device, args.project, args.name, args.patience,
              args.workers, args.seed))
    print(cmd)
    if args.dry_run:
        return 0

    if args.device != 'cpu':
        free = _free_mib()
        if free is not None and free < 1500:
            # The report's own rule: a resident 27B prose model leaves the card
            # without room, and the failure arrives as an allocation error.
            print('refusing to start: only %d MiB free on the GPU. '
                  '"ollama stop qwen3.6:27b" first, or pass --device cpu.'
                  % free)
            return 3

    record = train(args.data, args.model, args.epochs, args.imgsz, args.batch,
                   args.device, args.project, args.name, args.patience,
                   args.workers, args.seed)
    record['command'] = cmd

    if args.out_weights and os.path.exists(record['best_weights']):
        import shutil
        os.makedirs(os.path.dirname(os.path.abspath(args.out_weights)),
                    exist_ok=True)
        shutil.copyfile(record['best_weights'], args.out_weights)
        record['copied_to'] = os.path.abspath(args.out_weights)

    path = args.record or os.path.join(record['run_dir'], 'train_run.json')
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, 'w') as f:
        json.dump(record, f, indent=2)

    v = record['val']
    print('\ntrained %d epochs in %.1f s (%.2f h) at imgsz %d on %s'
          % (record['epochs_completed'], record['wall_clock_s'],
             record['wall_clock_h'], args.imgsz, record['gpu'] or args.device))
    print('val: precision %.4f  recall %.4f  mAP50 %.4f  mAP50-95 %.4f'
          % (v['precision'], v['recall'], v['map50'], v['map50_95']))
    for class_name, score in sorted(v['per_class_map50_95'].items()):
        print('  %-9s mAP50-95 %.4f' % (class_name, score))
    print('record: %s' % path)
    return 0


if __name__ == '__main__':
    sys.exit(_main(sys.argv[1:]))

