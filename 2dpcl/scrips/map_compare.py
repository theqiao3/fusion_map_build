#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#python3 [map_compare.py](http://_vscodecontentref_/3) --base_yaml [map_room_yuan.yaml](http://_vscodecontentref_/4) --other_yaml [map_room2.yaml](http://_vscodecontentref_/5) --out_dir src/2dpcl/map/compare_out
import argparse
import json
import math
import os
from dataclasses import dataclass
from typing import Tuple

import numpy as np
import yaml
from PIL import Image


@dataclass(frozen=True)
class RosMapSpec:
    image_path: str
    resolution: float
    origin_xy_yaw: Tuple[float, float, float]  # (x, y, yaw)
    negate: int
    occupied_thresh: float
    free_thresh: float


def _load_yaml_map(yaml_path: str) -> RosMapSpec:
    with open(yaml_path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f)

    image_path = data["image"]
    # 兼容相对路径：相对 yaml 所在目录
    if not os.path.isabs(image_path):
        image_path = os.path.normpath(os.path.join(os.path.dirname(yaml_path), image_path))

    origin = data.get("origin", [0.0, 0.0, 0.0])
    if len(origin) != 3:
        raise ValueError(f"origin must be [x, y, yaw], got: {origin}")

    return RosMapSpec(
        image_path=image_path,
        resolution=float(data["resolution"]),
        origin_xy_yaw=(float(origin[0]), float(origin[1]), float(origin[2])),
        negate=int(data.get("negate", 0)),
        occupied_thresh=float(data.get("occupied_thresh", 0.65)),
        free_thresh=float(data.get("free_thresh", 0.196)),
    )


def _read_pgm_grayscale(path: str) -> np.ndarray:
    img = Image.open(path)
    # PGM 通常是 L 模式；强制转为 L
    img = img.convert("L")
    # 注意：PGM 图像数组是“左上角为(0,0)”，而 ROS OccupancyGrid/YAML 的 origin
    # 表示“左下角为(0,0)”。为统一坐标，这里读入后做一次上下翻转，使得数组索引 y=0 对应地图底部。
    arr = np.array(img, dtype=np.uint8)
    return np.flipud(arr)


def _pgm_to_prob(arr_u8: np.ndarray, negate: int) -> np.ndarray:
    # ROS map_server 的惯例：
    #   if negate==0: occ = (255 - pixel) / 255
    #   if negate==1: occ = pixel / 255
    if negate not in (0, 1):
        raise ValueError(f"negate must be 0 or 1, got {negate}")
    if negate == 0:
        return (255.0 - arr_u8.astype(np.float32)) / 255.0
    return arr_u8.astype(np.float32) / 255.0


def _prob_to_class(prob: np.ndarray, free_thresh: float, occupied_thresh: float) -> np.ndarray:
    # 输出：0=free, 1=occupied, -1=unknown
    out = np.full(prob.shape, -1, dtype=np.int8)
    out[prob <= free_thresh] = 0
    out[prob >= occupied_thresh] = 1
    return out


def _grid_to_world(map_spec: RosMapSpec, gx: np.ndarray, gy: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    # ROS OccupancyGrid:
    #   world = origin + R(yaw) * ([gx+0.5, gy+0.5] * resolution)
    ox, oy, yaw = map_spec.origin_xy_yaw
    c = math.cos(yaw)
    s = math.sin(yaw)

    local_x = (gx.astype(np.float32) + 0.5) * map_spec.resolution
    local_y = (gy.astype(np.float32) + 0.5) * map_spec.resolution

    wx = ox + c * local_x - s * local_y
    wy = oy + s * local_x + c * local_y
    return wx, wy


def _world_to_grid_float(map_spec: RosMapSpec, wx: np.ndarray, wy: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    # 反变换：local = R(-yaw) * (world - origin)
    ox, oy, yaw = map_spec.origin_xy_yaw
    c = math.cos(yaw)
    s = math.sin(yaw)

    dx = wx.astype(np.float32) - ox
    dy = wy.astype(np.float32) - oy

    local_x = c * dx + s * dy
    local_y = -s * dx + c * dy

    gx = local_x / map_spec.resolution - 0.5
    gy = local_y / map_spec.resolution - 0.5
    return gx, gy


def _resample_classes_to_base_grid(
    base_spec: RosMapSpec,
    base_shape: Tuple[int, int],
    other_spec: RosMapSpec,
    other_class: np.ndarray,
) -> np.ndarray:
    # base_shape: (H, W)
    h, w = base_shape

    gx = np.tile(np.arange(w, dtype=np.int32)[None, :], (h, 1))
    gy = np.tile(np.arange(h, dtype=np.int32)[:, None], (1, w))

    wx, wy = _grid_to_world(base_spec, gx, gy)
    ogx_f, ogy_f = _world_to_grid_float(other_spec, wx, wy)

    ogx = np.rint(ogx_f).astype(np.int32)
    ogy = np.rint(ogy_f).astype(np.int32)

    aligned = np.full((h, w), -1, dtype=np.int8)

    valid = (
        (ogx >= 0)
        & (ogy >= 0)
        & (ogx < other_class.shape[1])
        & (ogy < other_class.shape[0])
    )

    aligned[valid] = other_class[ogy[valid], ogx[valid]]
    return aligned


def _compute_metrics(base_cls: np.ndarray, other_aligned_cls: np.ndarray) -> dict:
    # 只在双方都已知的区域比较
    known = (base_cls != -1) & (other_aligned_cls != -1)
    if known.sum() == 0:
        return {
            "error": "no overlapping known cells",
            "known_overlap_cells": 0,
        }

    base_occ = (base_cls == 1) & known
    base_free = (base_cls == 0) & known
    other_occ = (other_aligned_cls == 1) & known
    other_free = (other_aligned_cls == 0) & known

    tp = int(np.logical_and(base_occ, other_occ).sum())
    tn = int(np.logical_and(base_free, other_free).sum())
    fp = int(np.logical_and(base_free, other_occ).sum())
    fn = int(np.logical_and(base_occ, other_free).sum())

    precision = tp / (tp + fp) if (tp + fp) > 0 else 0.0
    recall = tp / (tp + fn) if (tp + fn) > 0 else 0.0
    f1 = (2 * precision * recall / (precision + recall)) if (precision + recall) > 0 else 0.0

    # IoU 只看 occupied
    union = int(np.logical_or(base_occ, other_occ).sum())
    inter = int(np.logical_and(base_occ, other_occ).sum())
    iou_occ = inter / union if union > 0 else 0.0

    # unknown 覆盖率（在 base 网格上）
    base_unknown = float((base_cls == -1).mean())
    other_unknown = float((other_aligned_cls == -1).mean())

    return {
        "known_overlap_cells": int(known.sum()),
        "confusion": {"tp": tp, "tn": tn, "fp": fp, "fn": fn},
        "precision": precision,
        "recall": recall,
        "f1": f1,
        "iou_occ": iou_occ,
        "unknown_rate_base": base_unknown,
        "unknown_rate_other_aligned": other_unknown,
    }


def _write_diff_images(out_dir: str, base_cls: np.ndarray, other_cls: np.ndarray) -> None:
    # 生成三张可视化：
    #   fp: base=free, other=occ (红)
    #   fn: base=occ, other=free (蓝)
    #   agree_occ: base=occ, other=occ (黑)
    # 背景（其它/unknown）为白
    h, w = base_cls.shape
    rgb = np.full((h, w, 3), 255, dtype=np.uint8)

    known = (base_cls != -1) & (other_cls != -1)
    base_occ = (base_cls == 1) & known
    base_free = (base_cls == 0) & known
    other_occ = (other_cls == 1) & known
    other_free = (other_cls == 0) & known

    fp = base_free & other_occ
    fn = base_occ & other_free
    agree_occ = base_occ & other_occ

    rgb[agree_occ] = np.array([0, 0, 0], dtype=np.uint8)
    rgb[fp] = np.array([255, 0, 0], dtype=np.uint8)
    rgb[fn] = np.array([0, 0, 255], dtype=np.uint8)

    # 写文件时恢复到标准图像坐标（左上角为(0,0)）方便直接查看
    Image.fromarray(np.flipud(rgb), mode="RGB").save(os.path.join(out_dir, "diff_fp_red_fn_blue.png"))


def main() -> int:
    ap = argparse.ArgumentParser(description="Align and compare two ROS 2D maps (.yaml + .pgm) in world coordinates")
    ap.add_argument("--base_yaml", required=True, help="Baseline map yaml (e.g. Cartographer map)")
    ap.add_argument("--other_yaml", required=True, help="Map to evaluate yaml (e.g. fusion_map)")
    ap.add_argument("--out_dir", required=True, help="Output directory")
    args = ap.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)

    base_spec = _load_yaml_map(args.base_yaml)
    other_spec = _load_yaml_map(args.other_yaml)

    base_pgm = _read_pgm_grayscale(base_spec.image_path)
    other_pgm = _read_pgm_grayscale(other_spec.image_path)

    base_prob = _pgm_to_prob(base_pgm, base_spec.negate)
    other_prob = _pgm_to_prob(other_pgm, other_spec.negate)

    base_cls = _prob_to_class(base_prob, base_spec.free_thresh, base_spec.occupied_thresh)
    other_cls = _prob_to_class(other_prob, other_spec.free_thresh, other_spec.occupied_thresh)

    other_aligned = _resample_classes_to_base_grid(
        base_spec=base_spec,
        base_shape=base_cls.shape,
        other_spec=other_spec,
        other_class=other_cls,
    )

    metrics = _compute_metrics(base_cls, other_aligned)

    with open(os.path.join(args.out_dir, "metrics.json"), "w", encoding="utf-8") as f:
        json.dump(metrics, f, ensure_ascii=False, indent=2)

    _write_diff_images(args.out_dir, base_cls, other_aligned)

    # 额外输出：对齐后的 other 占据图（灰度）便于肉眼查看
    # 约定：unknown=205, free=254(白), occ=0(黑)
    vis = np.full(base_cls.shape, 205, dtype=np.uint8)
    vis[other_aligned == 0] = 254
    vis[other_aligned == 1] = 0
    # 写文件时恢复到标准图像坐标（左上角为(0,0)）
    Image.fromarray(np.flipud(vis), mode="L").save(os.path.join(args.out_dir, "other_aligned_on_base_grid.pgm"))

    # 同时写一个“对齐后”的 yaml（以 base 的网格定义为准）
    aligned_yaml = {
        "image": os.path.join(args.out_dir, "other_aligned_on_base_grid.pgm"),
        "resolution": float(base_spec.resolution),
        "origin": [float(base_spec.origin_xy_yaw[0]), float(base_spec.origin_xy_yaw[1]), float(base_spec.origin_xy_yaw[2])],
        "negate": 0,
        "occupied_thresh": float(base_spec.occupied_thresh),
        "free_thresh": float(base_spec.free_thresh),
    }
    with open(os.path.join(args.out_dir, "other_aligned_on_base_grid.yaml"), "w", encoding="utf-8") as f:
        yaml.safe_dump(aligned_yaml, f, sort_keys=False)

    print(json.dumps(metrics, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
