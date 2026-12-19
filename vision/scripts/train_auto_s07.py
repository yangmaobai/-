import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
base = ROOT / "dataset/suites/cone_ball_ft_v2"
new_exp = ROOT / "dataset/suites/auto_s07_raw"
out = ROOT / "dataset/suites/auto_s07_ft_v3"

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

new_imgs = sorted((new_exp / "images" / "train").glob("*.jpg"))
n_tr = n_va = 0
for idx, img in enumerate(new_imgs):
    lbl = new_exp / "labels" / "train" / (img.stem + ".txt")
    if idx % 6 == 3:
        shutil.copy2(img, out / "images" / "val" / img.name)
        shutil.copy2(lbl, out / "labels" / "val" / lbl.name)
        n_va += 1
    else:
        for rep in ("", "_dup2"):
            shutil.copy2(img, out / "images" / "train" / (img.stem + rep + ".jpg"))
            shutil.copy2(lbl, out / "labels" / "train" / (img.stem + rep + ".txt"))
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
c_tr = len(list((out / "images" / "train").glob("*.jpg")))
c_va = len(list((out / "images" / "val").glob("*.jpg")))
c_te = len(list((out / "images" / "test").glob("*.jpg")))
print(f"MERGED SUITE READY: train={c_tr} (incl {n_tr}x2 new), val={c_va} (incl {n_va} new), test={c_te}", flush=True)

from ultralytics import YOLO
model = YOLO(str(ROOT / "runs/experiments/cone_ball_ft_v2/weights/best.pt"))
model.train(
    data=str(out / "data.yaml"),
    epochs=20,
    patience=20,
    batch=8,
    imgsz=640,
    device="0",
    workers=0,
    project=str(ROOT / "runs/experiments"),
    name="auto_s07_ft_v3",
    exist_ok=True,
    optimizer="AdamW",
    lr0=0.00015,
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
