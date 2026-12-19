"""Score MaixCAM 2 board_eval.py output on s02_unseen30 with the same strict instance score as the PC."""
import sys, json
from pathlib import Path
import numpy as np, cv2
sys.path.insert(0, '/home/user/smart-sorting/vision/scripts')
import evaluate_focused as ef

root = Path('/mnt/user-data/uploads/Smart_sorting/dataset/_peek/s02_unseen30')
out = Path(sys.argv[1])
records = []
for jf in sorted(out.glob('*.json')):
    if jf.name == 'summary.json':
        continue
    d = json.loads(jf.read_text())
    W, H = d['width'], d['height']
    stem = Path(d['image']).stem
    truth = ef.read_polygons(root / 'labels' / 'test' / (stem + '.txt'), W, H)
    preds, masks = [], []
    for o in d['objects']:
        x, y, w, h = int(o['x']), int(o['y']), int(o['w']), int(o['h'])
        full = np.zeros((H, W), bool)
        raw = np.fromfile(out / o['mask'], np.uint8).reshape(o['mask_h'], o['mask_w'])
        x0, y0, x1, y1 = max(0, x), max(0, y), min(W, x + w), min(H, y + h)
        if x1 > x0 and y1 > y0 and raw.size:
            m = cv2.resize(raw, (x + w - x, y + h - y), interpolation=cv2.INTER_LINEAR) > 127
            full[y0:y1, x0:x1] = m[y0 - y:y1 - y, x0 - x:x1 - x]
        preds.append({'class_id': o['class_id'], 'confidence': o['score']})
        masks.append(full)
    ious = np.zeros((len(truth), len(preds)))
    for i, tm in enumerate(ef.masks_from_truth(truth, W, H)):
        for j, pm in enumerate(masks):
            ious[i, j] = np.count_nonzero(tm & pm) / max(1, np.count_nonzero(tm | pm))
    records.append({'image': d['image'], 'truth_classes': [c for c, _ in truth], 'predictions': preds, 'ious': ious.tolist()})
r = ef.score_records(records)
res = {k: r[k] for k in ['strict_instance_score', 'missed_instances', 'duplicate_detections', 'spurious_detections', 'instance_count']}
res['per_class'] = {k: f"{v['clean_correct']}/{v['instances']}" for k, v in r['per_class'].items()}
res['images'] = len(records)
print(json.dumps(res, ensure_ascii=False, indent=1))
