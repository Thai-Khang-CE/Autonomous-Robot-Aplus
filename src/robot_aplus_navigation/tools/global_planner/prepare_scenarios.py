"""Select deterministic pairs per map, without consulting either NavFn result."""

import hashlib
import shutil
import re
import csv
import yaml
import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt, label

TARGETS = (1.6, 3, 4, 5, 6, 7, 8, 9, 6, 8)


def prepare(root, source, pairs):
    files = sorted(source.glob("*.map.yaml"), key=lambda f: ("validation" not in f.name, f.name))
    required = {f"{family}_held_out_test_00.map.yaml" for family in ("open", "indoor", "narrow")}
    missing = required.difference(f.name for f in files)
    if missing:
        raise ValueError(f"Missing representative maps for the three panels: {sorted(missing)}")
    seen = {}
    with (root / "worlds.csv").open("x") as out:
        writer = csv.writer(out)
        writer.writerow(["world", "split", "map_sha256", "same_map_as", "sdf_sha256"])
        for file in files:
            name = file.name.removesuffix(".map.yaml")
            if not re.fullmatch(r"(open|indoor|narrow)_(validation|held_out_test)_[0-9]+", name):
                raise ValueError(f"Unexpected world name: {name}")
            dst = root / "inputs" / name.split("_")[0] / name
            dst.mkdir(parents=True)
            for suffix in [".sdf", ".map.yaml", ".pgm"]:
                shutil.copyfile(file.parent / (name + suffix), dst / (name + suffix))
            spec = yaml.safe_load(file.read_text())
            if (
                spec["image"] != name + ".pgm"
                or spec["resolution"] != 0.1
                or spec["origin"][2] != 0
            ):
                raise ValueError(f"Expected a matching 0.1 m axis-aligned map for {name}")
            img = dst / spec["image"]
            with Image.open(img) as image:
                if image.size != (100, 80):
                    raise ValueError("NavFn replay requires 100 x 80 maps")
            digest = hashlib.sha256(img.read_bytes()).hexdigest()
            writer.writerow(
                [
                    name,
                    "validation" if "validation" in name else "test",
                    digest,
                    seen.get(digest, ""),
                    hashlib.sha256((dst / (name + ".sdf")).read_bytes()).hexdigest(),
                ]
            )
            seen.setdefault(digest, name)
            free = np.flipud(np.array(Image.open(img))) > 205
            res = spec["resolution"]
            dist = distance_transform_edt(free) * res
            comp, _ = label(dist >= 0.35)
            pts = np.argwhere((dist >= 0.55) & (comp == np.bincount(comp.ravel())[1:].argmax() + 1))
            rng = np.random.default_rng(int(digest[:12], 16))
            pool = []
            for a, b in rng.choice(pts, (700, 2)):
                length = np.linalg.norm(b - a) * res
                if length < 1.2:
                    continue
                line = np.rint(np.linspace(a, b, 180)).astype(int)
                blocked = bool(np.min(dist[tuple(line.T)]) < 0.25)
                pool.append((length, blocked, a, b))
            cases = []
            used = []
            for i in range(pairs):
                target = TARGETS[i % len(TARGETS)]

                def score(item):
                    length, blocked, a, b = item
                    return (
                        abs(length - target)
                        + 3 * (blocked != (i % 2 == 1))
                        + 30
                        * any(
                            np.linalg.norm(a - x) < 6 or np.linalg.norm(b - y) < 6 for x, y in used
                        )
                    )

                if not pool:
                    raise ValueError(f"Insufficient distinct pairs in {name}")
                length, blocked, a, b = min(pool, key=score)
                pool = [
                    row
                    for row in pool
                    if not (np.array_equal(row[2], a) and np.array_equal(row[3], b))
                ]
                used.append((a, b))

                def xy(pt):
                    return np.round(
                        np.array(spec["origin"][:2]) + pt[::-1] * res + 0.0001, 4
                    ).tolist()

                cases.append(
                    dict(
                        name=f"route_{i + 1:02d}",
                        start=xy(a),
                        goal=xy(b),
                        expected="success",
                        direct_distance_m=round(float(length), 4),
                        direct_clearance_below_025=blocked,
                    )
                )
            (dst / "cases.yaml").write_text(
                yaml.safe_dump({"frame_id": "map", "cases": cases}, sort_keys=False)
            )
