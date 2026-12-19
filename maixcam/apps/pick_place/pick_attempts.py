"""Session-local object attempts; associate detections in calibrated coordinates."""


class PickAttempts:
    def __init__(self, radius_mm=15.0, limit=2, retry_radius_mm=35.0):
        self.radius10 = radius_mm * 10.0
        self.retry_radius10 = max(self.radius10, retry_radius_mm * 10.0)
        self.limit = limit
        self.records = {}
        self.next_id = 1

    @staticmethod
    def _sig(blob):
        if not blob:
            return None
        shape = blob.get("shape_name")
        color = blob.get("color")
        size_mm = blob.get("size_mm")
        if shape and color:
            return ("ai", shape, color, size_mm)
        if color:
            return ("bg", color, size_mm)
        return None

    @staticmethod
    def _same_sig(a, b):
        if not a or not b or a[0] != b[0]:
            return False
        # 同类别+同颜色必须一致；尺寸都存在时也要一致
        if a[0] == "ai":
            if a[1] != b[1] or a[2] != b[2]:
                return False
            return a[3] is None or b[3] is None or a[3] == b[3]
        if a[1] != b[1]:
            return False
        return a[2] is None or b[2] is None or a[2] == b[2]

    def ensure(self, blob):
        key = blob.get("pick_id")
        if key not in self.records:
            key = self.next_id
            self.next_id += 1
            self.records[key] = {"xy": tuple(blob["m10"]), "attempts": 0, "sig": self._sig(blob)}
            blob["pick_id"] = key
        else:
            sig = self._sig(blob)
            if sig is not None:
                self.records[key]["sig"] = sig
        return key

    def update(self, blobs):
        # Match one-to-one, closest pairs first. A neighboring object with its
        # own track must not inherit another object's failed attempts.
        pairs = []
        for i, b in enumerate(blobs):
            x, y = b["m10"]
            for key, rec in self.records.items():
                dx, dy = x - rec["xy"][0], y - rec["xy"][1]
                d2 = dx * dx + dy * dy
                if d2 <= self.radius10 ** 2:
                    pairs.append((d2, key, i))
        used_keys, used_blobs = set(), set()
        for _, key, i in sorted(pairs):
            if key in used_keys or i in used_blobs:
                continue
            blobs[i]["pick_id"] = key
            self.records[key]["xy"] = tuple(blobs[i]["m10"])
            sig = self._sig(blobs[i])
            if sig is not None:
                self.records[key]["sig"] = sig
            used_keys.add(key)
            used_blobs.add(i)
        # 二段放宽匹配：仅针对「已经失败过且在常规半径内消失」的轨迹，在 retry_radius_mm 内按同类别+同色找回被碰滚的物块
        retry_pairs = []
        for key, rec in self.records.items():
            if key in used_keys or rec["attempts"] <= 0 or not rec.get("sig"):
                continue
            rx, ry = rec["xy"]
            for i, b in enumerate(blobs):
                if i in used_blobs:
                    continue
                if not self._same_sig(rec["sig"], self._sig(b)):
                    continue
                dx, dy = b["m10"][0] - rx, b["m10"][1] - ry
                d2 = dx * dx + dy * dy
                if d2 <= self.retry_radius10 ** 2:
                    retry_pairs.append((d2, key, i))
        for _, key, i in sorted(retry_pairs):
            if key in used_keys or i in used_blobs:
                continue
            blobs[i]["pick_id"] = key
            self.records[key]["xy"] = tuple(blobs[i]["m10"])
            sig = self._sig(blobs[i])
            if sig is not None:
                self.records[key]["sig"] = sig
            used_keys.add(key)
            used_blobs.add(i)
        for key in list(self.records):
            if key not in used_keys and self.records[key]["attempts"] == 0:
                del self.records[key]
        for i, b in enumerate(blobs):
            if i not in used_blobs:
                b.pop("pick_id", None)
                self.ensure(b)

    def reconcile_miss(self, key, before_ids, blobs):
        # A missed object can roll beyond the ordinary matching radius. If all
        # other objects stayed matched and there is exactly one new detection,
        # carry its attempt history to that sole replacement, not a fresh ID.
        if key not in self.records or len(blobs) != len(before_ids):
            return False
        after_ids = {b["pick_id"] for b in blobs}
        if before_ids - after_ids != {key}:
            return False
        replacements = [b for b in blobs if b["pick_id"] not in before_ids]
        if len(replacements) != 1:
            return False
        b = replacements[0]
        replacement = self.records[b["pick_id"]]
        if replacement["attempts"] != 0:
            return False
        self.records.pop(b["pick_id"])
        self.records[key]["xy"] = tuple(b["m10"])
        sig = self._sig(b)
        if sig is not None:
            self.records[key]["sig"] = sig
        b["pick_id"] = key
        return True

    def count(self, key):
        return self.records.get(key, {}).get("attempts", 0)

    def allowed(self, blob):
        return self.count(blob.get("pick_id")) < self.limit

    def blocked_point(self, xy):
        return any(r["attempts"] >= self.limit and
                   (r["xy"][0] - xy[0]) ** 2 + (r["xy"][1] - xy[1]) ** 2 <= self.radius10 ** 2
                   for r in self.records.values())

    def begin(self, blob):
        key = self.ensure(blob)
        if not self.allowed(blob):
            raise ValueError("object attempt limit reached")
        self.records[key]["attempts"] += 1
        return key, self.count(key)

    def success(self, key):
        self.records.pop(key, None)

    def reset_failed(self):
        """在 3 分钟时限内只剩失败过的物块时清空失败次数，允许新一轮持续重试。"""
        n = 0
        for rec in self.records.values():
            if rec["attempts"] > 0:
                rec["attempts"] = 0
                n += 1
        return n
