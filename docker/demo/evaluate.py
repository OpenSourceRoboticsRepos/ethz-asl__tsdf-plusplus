#!/usr/bin/env python3
"""Compare the TSDF++ reconstruction of the moving box with its ground-truth pose.

Reads <out>/tpp_objects/tpp_object_2.ply (iso-surface of the box's own object
volume, which TSDF++ moves with the ICP-tracked pose) and gt_poses.json.
Reports the mean absolute distance of mesh vertices to the box surface at the
final GT pose and at the initial GT pose (what a static map would give), plus
the centroid displacement vs the GT displacement.
"""
import json
import math
import os
import sys

import numpy as np


def read_ply_vertices(path):
    with open(path, "rb") as f:
        n = 0
        fmt = "ascii"
        while True:
            line = f.readline().decode().strip()
            if line.startswith("format"):
                fmt = line.split()[1]
            if line.startswith("element vertex"):
                n = int(line.split()[2])
            if line == "end_header":
                break
        if fmt != "ascii":
            raise RuntimeError("only ascii PLY supported, got " + fmt)
        v = [list(map(float, f.readline().split()[:3])) for _ in range(n)]
    return np.array(v).reshape(-1, 3)


def box_sdf(p_W, center, yaw, half):
    c, s = math.cos(yaw), math.sin(yaw)
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    p = (p_W - center) @ R
    q = np.abs(p) - half
    outside = np.linalg.norm(np.maximum(q, 0), axis=1)
    inside = np.minimum(np.max(q, axis=1), 0)
    return outside + inside


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "/output"
    gt = json.load(open(os.path.join(out, "gt_poses.json")))
    half = np.array(gt["box_half_extents"])
    first, last = gt["poses"][0], gt["poses"][-1]
    path = os.path.join(out, "tpp_objects", "tpp_object_2.ply")
    if not os.path.exists(path):
        print("[demo] box object mesh not found:", path)
        print("[demo] RESULT: FAIL")
        return 1
    V = read_ply_vertices(path)
    bg_path = os.path.join(out, "tpp_objects", "tpp_object_1.ply")
    n_bg = len(read_ply_vertices(bg_path)) if os.path.exists(bg_path) else 0
    n_map = len(read_ply_vertices(os.path.join(out, "tpp_map.ply"))) if os.path.exists(os.path.join(out, "tpp_map.ply")) else 0

    d_final = np.abs(box_sdf(V, np.array(last["center"]), last["yaw"], half))
    d_init = np.abs(box_sdf(V, np.array(first["center"]), first["yaw"], half))
    gt_disp = np.array(last["center"]) - np.array(first["center"])

    m = {
        "frames": len(gt["poses"]),
        "box_mesh_vertices": int(len(V)),
        "background_mesh_vertices": n_bg,
        "full_map_mesh_vertices": n_map,
        "mean_abs_dist_to_gt_final_pose_m": float(d_final.mean()),
        "median_abs_dist_to_gt_final_pose_m": float(np.median(d_final)),
        "frac_vertices_within_2cm_final": float((d_final < 0.02).mean()),
        "mean_abs_dist_to_gt_initial_pose_m": float(d_init.mean()),
        "gt_translation_m": gt_disp.tolist(),
        "gt_rotation_deg": math.degrees(last["yaw"] - first["yaw"]),
    }
    json.dump(m, open(os.path.join(out, "metrics.json"), "w"), indent=1)
    for k, v in m.items():
        print("[demo] %-38s %s" % (k, v))
    ok = (len(V) > 500 and n_bg > 1000 and m["mean_abs_dist_to_gt_final_pose_m"] < 0.015
          and m["frac_vertices_within_2cm_final"] > 0.8)
    print("[demo] box surface error at final GT pose: %.1f mm (vs %.1f mm w.r.t. initial pose)"
          % (1000 * m["mean_abs_dist_to_gt_final_pose_m"], 1000 * m["mean_abs_dist_to_gt_initial_pose_m"]))
    print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
