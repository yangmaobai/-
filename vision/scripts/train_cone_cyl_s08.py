from collections import Counter
import shutil
from pathlib import Path

NAMES = ["cylinder", "cube", "cuboid", "tri_prism", "pent_prism", "hex_prism", "cone", "tetrahedron", "sphere"]
ROOT = Path(__file__).resolve().parents[2]
base = ROOT / "dataset/suites/auto_s07_ft_v3"
new_exp = ROOT / "dataset/suites/cone_cyl_s08_raw"
out = ROOT / "dataset/suites/cone_cyl_s08_ft_v4"


def count_classes(label_dir: Path) -> Counter:
    c = Counter()
    for p in label_dir.glob("*.txt"):
        for line in p.read_text(encoding="utf-8").splitlines():
            line = line.strip()
            if line:
                c[int(line.split()[0])] += 1
    return c


def has_cube_or_other(lbl_path: Path) -> bool:
    if not lbl_path.exists():
        return False
    for line in lbl_path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if line and int(line.split()[0]) in (1, 2, 3, 4, 5):  # cube/cuboid/prisms
            return True
    return False


if out.exists():
    shutil.rmtree(out)

for split in ("train", "val", "test"):
    (out / "images" / split).mkdir(parents=True, exist_ok=True)
    (out / "labels" / split).mkdir(parents=True, exist_ok=True)
    for img in sorted((base / "images" / split).glob("*.jpg")):
        lbl = base / "labels" / split / (img.stem + ".txt")
        shutil.copy2(img, out / "images" / split / img.name)
        if lbl.exists():
            shutil.copy2(lbl, out / "labels" / split / lbl.name)

# Replay boost for images containing cube/cuboid/prisms so non-round classes never lose prior weight
cube_boost = 0
for img in sorted((base / "images" / "train").glob("*.jpg")):
    if img.stem.endswith("_dup2"):
        continue
    lbl = base / "labels" / "train" / (img.stem + ".txt")
    if has_cube_or_other(lbl):
        shutil.copy2(img, out / "images" / "train" / (img.stem + "_cbal.jpg"))
        shutil.copy2(lbl, out / "labels" / "train" / (img.stem + "_cbal.txt"))
        cube_boost += 1

# Add cone_cyl_s08 at 1x weight (22 train + 4 val)
new_imgs = sorted((new_exp / "images" / "train").glob("*.jpg"))
n_tr = n_va = 0
for idx, img in enumerate(new_imgs):
    lbl = new_exp / "labels" / "train" / (img.stem + ".txt")
    if idx % 6 == 2:
        shutil.copy2(img, out / "images" / "val" / img.name)
        shutil.copy2(lbl, out / "labels" / "val" / lbl.name)
        n_va += 1
    else:
        shutil.copy2(img, out / "images" / "train" / img.name)
        shutil.copy2(lbl, out / "labels" / "train" / lbl.name)
        n_tr += 1

data_yaml = (
    f"path: {out.resolve().as_posix()}\n"
    "train: images/train\n"
    "val: images/val\n"
    "test: images/test\n"
    "nc: 9\n"
    "names: [cylinder, cube, cuboid, tri_prism, pent_prism, hex_prism, cone, tetrahedron, sphere]\n"
)
(out / "data.yaml").write_text(data_yaml, encoding="utf-8")

tr_counts = count_classes(out / "labels" / "train")
va_counts = count_classes(out / "labels" / "val")
print(
    f"BALANCED SUITE READY: train={len(list((out/'images/train').glob('*.jpg')))} "
    f"(cube_boost=+{cube_boost}, new_1x=+{n_tr}), "
    f"val={len(list((out/'images/val').glob('*.jpg')))} (new=+{n_va})",
    flush=True,
)
print("TRAIN_CLASS_COUNTS:", {NAMES[k]: tr_counts[k] for k in range(len(NAMES)) if tr_counts[k]}, flush=True)
print("VAL_CLASS_COUNTS:  ", {NAMES[k]: va_counts[k] for k in range(len(NAMES)) if va_counts[k]}, flush=True)

from ultralytics import YOLO

old_pt = ROOT / "runs/experiments/auto_s07_ft_v3/weights/best.pt"
model = YOLO(str(old_pt))
model.train(
    data=str(out / "data.yaml"),
    epochs=18,
    patience=18,
    batch=8,
    imgsz=640,
    device="0",
    workers=0,
    project=str(ROOT / "runs/experiments"),
    name="cone_cyl_s08_ft_v4",
    exist_ok=True,
    optimizer="AdamW",
    lr0=0.00010,
    lrf=0.01,
    cos_lr=True,
    warmup_epochs=1.0,
    mosaic=0.0,
    close_mosaic=10,
    mask_ratio=2,
    amp=False,
    seed=42,
)
print("TRAIN_DONE", flush=True)

# Side-by-side val comparison on the exact same 28-image balanced val set
new_pt = ROOT / "runs/experiments/cone_cyl_s08_ft_v4/weights/best.pt"
for tag, p in (("OLD_v3", old_pt), ("NEW_v4", new_pt)):
    res = YOLO(str(p)).val(data=str(out / "data.yaml"), split="val", imgsz=640, batch=8, device="0", workers=0, verbose=False)
    print(f"COMPARE {tag}: all_box_mAP50={res.box.map50:.4f} all_mask_mAP50={res.seg.map50:.4f}", flush=True)
    for ci, name in enumerate(NAMES):
        if ci in res.box.ap_class_index:
            pos = list(res.box.ap_class_index).index(ci)
            if name in ("cylinder", "cube", "cone", "sphere"):
                print(f"  {tag} {name:10s}: P={res.box.p[pos]:.3f} R={res.box.r[pos]:.3f} mAP50={res.box.ap50[pos]:.3f}", flush=True)
