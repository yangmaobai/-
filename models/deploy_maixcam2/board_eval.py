"""Run the shape model on MaixCAM 2 over a folder of 640x480 images and dump what the board sees.

    python3 board_eval.py /root/models/shape_seg/shape_seg.mud /root/shape_eval/images /root/shape_eval/out

Per image it writes <stem>.json (boxes, classes, scores, per-call time) and one raw grayscale mask per object
(<stem>_<k>.u8, uint8 row-major, box-sized, as MaixPy returns it). Thresholds match the PC evaluation: conf 0.25, IoU 0.7,
then a cross-class (agnostic) NMS at IoU 0.7, which MaixPy's own per-class NMS does not do.
"""
import json, os, sys
from maix import image, nn, time

CONF, IOU = 0.25, 0.7


def box_iou(a, b):
    ix = max(0, min(a.x + a.w, b.x + b.w) - max(a.x, b.x))
    iy = max(0, min(a.y + a.h, b.y + b.h) - max(a.y, b.y))
    inter = ix * iy
    union = a.w * a.h + b.w * b.h - inter
    return inter / union if union > 0 else 0.0


def agnostic_nms(objs):
    keep = []
    for o in sorted(objs, key=lambda o: -o.score):
        if all(box_iou(o, k) <= IOU for k in keep):
            keep.append(o)
    return keep


def main(mud, src, out):
    os.makedirs(out, exist_ok=True)
    model = nn.YOLO11(model=mud, dual_buff=False)
    print("input", model.input_width(), model.input_height(), "labels", model.labels)
    times = []
    for name in sorted(os.listdir(src)):
        if not name.lower().endswith((".jpg", ".png")):
            continue
        stem = os.path.splitext(name)[0]
        img = image.load(os.path.join(src, name), format=image.Format.FMT_RGB888)
        t0 = time.ticks_us()
        objs = agnostic_nms(list(model.detect(img, conf_th=CONF, iou_th=IOU)))
        dt = (time.ticks_us() - t0) / 1000
        times.append(dt)
        rows = []
        for k, o in enumerate(objs):
            row = {"x": o.x, "y": o.y, "w": o.w, "h": o.h, "class_id": o.class_id, "score": o.score}
            if o.seg_mask is not None:
                # MaixPy cannot save GRAYSCALE as PNG; write the raw uint8 bytes (row-major, mask_w x mask_h).
                row["mask"] = f"{stem}_{k}.u8"
                row["mask_w"], row["mask_h"] = o.seg_mask.width(), o.seg_mask.height()
                with open(os.path.join(out, row["mask"]), "wb") as f:
                    f.write(bytes(o.seg_mask.to_bytes()))
            rows.append(row)
        with open(os.path.join(out, stem + ".json"), "w") as f:
            json.dump({"image": name, "width": img.width(), "height": img.height(), "ms": dt, "objects": rows}, f)
        print(name, len(rows), "%.1f ms" % dt)
    img = image.load(os.path.join(src, sorted(os.listdir(src))[0]), format=image.Format.FMT_RGB888)
    loop = []
    for _ in range(50):
        t0 = time.ticks_us(); model.detect(img, conf_th=CONF, iou_th=IOU); loop.append((time.ticks_us() - t0) / 1000)
    loop.sort()
    summary = {"images": len(times), "median_ms_eval": sorted(times)[len(times) // 2] if times else None,
               "median_ms_loop50": loop[25], "min_ms_loop50": loop[0]}
    with open(os.path.join(out, "summary.json"), "w") as f:
        json.dump(summary, f)
    print(summary)


if __name__ == "__main__":
    main(*sys.argv[1:4])
