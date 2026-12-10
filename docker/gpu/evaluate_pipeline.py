#!/usr/bin/env python3
"""Summarise a pipeline run: Mask R-CNN detections, TSDF++ objects and their ICP pose drift."""
import collections
import glob
import json
import os
import re
import statistics
import sys

import numpy as np

out = sys.argv[1]
det = json.load(open(os.path.join(out, 'detections.json')))
frames = json.load(open(os.path.join(out, 'frames.json')))
log = open(os.path.join(out, 'pipeline.log')).read()

D = det['detections']
cls = collections.Counter(c for d in D for c, s in zip(d['classes'], d['scores']))
lat = [d['latency_s'] for d in D]
n_int = len(re.findall(r'Integrating frame', log))
poses = collections.defaultdict(list)
F = r'(-?[\d.e+-]+|-?nan)'
pat = (r'\[osrr-pose\] object (\d+) class (\d+) points (\d+) step_t (\S+) step_r_deg (\S+) acc_t (\S+) '
       r'acc_r_deg (\S+) T_acc .*?seg_centroid_G [^\n]*')
c0 = {}
for m in re.finditer(pat, log):
    g = list(m.groups()[:7]) + re.findall(r'-?\d+(?:\.\d*)?(?:e[+-]?\d+)?', m.group(0).split(' T_acc ')[1].replace('seg_centroid_G', ' '))
    oid, c, npts = int(g[0]), int(g[1]), int(g[2])
    st, sr, at, ar = map(float, g[3:7])
    t = np.array(list(map(float, g[7:10]))); qw, qx, qy, qz = map(float, g[10:14])
    cen = np.array(list(map(float, g[14:17])))
    # T_acc is the object pose T_G_O (origin at the object); compare with its first tracked pose.
    q = np.array([qw, qx, qy, qz])
    first = c0.setdefault(oid, (t, q))
    disp = float(np.linalg.norm(t - first[0]))
    rot = float(np.degrees(2 * np.arccos(min(1.0, abs(float(np.dot(q, first[1])))))))
    poses[oid].append((c, npts, st, sr, disp, rot))
names = None
try:
    import yaml
    names = yaml.safe_load(open(glob.glob('/catkin_ws/src/tsdf-plusplus/tsdf_plusplus_ros/config/coco_classes.yaml')[0]))['semantic_classes']
except Exception:
    pass
objs = sorted(glob.glob(os.path.join(out, 'tpp_objects', '*.ply')))

print('[gpu] frames published            %d' % len(frames))
print('[gpu] Mask R-CNN results          %d (frames with >=1 detection: %d)' % (len(D), sum(1 for d in D if d['classes'])))
if lat:
    print('[gpu] Mask R-CNN result latency   median %.2f s (image stamp -> result)' % statistics.median(lat))
print('[gpu] detections by class         %s' % dict(cls.most_common(12)))
print('[gpu] segment clouds per frame    median %s' % (statistics.median(det['segments_per_frame'].values()) if det['segments_per_frame'] else 0))
print('[gpu] TSDF++ frames integrated    %d' % n_int)
print('[gpu] tracked objects (ICP)       %d' % len(poses))
final = []
for oid, p in sorted(poses.items()):
    c = p[-1][0]
    cname = names[c] if names and c < len(names) else str(c)
    final.append((oid, cname, len(p), p[-1][4], p[-1][5], max(q[4] for q in p)))
    print('[gpu]   object %3d %-14s tracked %3d frames  final displacement %.3f m  rot %.2f deg  max displ. %.3f m'
          % (oid, cname, len(p), p[-1][4], p[-1][5], max(q[4] for q in p)))
print('[gpu] saved object meshes         %d %s' % (len(objs), [os.path.basename(o) for o in objs][:20]))
acc = [f[3] for f in final if f[2] >= 3]
metrics = {'frames_published': len(frames), 'maskrcnn_results': len(D), 'classes': dict(cls),
           'frames_integrated': n_int, 'tracked_objects': [dict(zip(
               ['object', 'class', 'frames', 'final_displacement_m', 'final_r_deg', 'max_displacement_m'], f)) for f in final],
           'saved_objects': len(objs)}
if acc:
    metrics['median_final_displacement_m'] = statistics.median(acc)
    print('[gpu] median final displacement of tracked objects since first tracked (>=3 frames; scene is static): %.3f m' % statistics.median(acc))
json.dump(metrics, open(os.path.join(out, 'metrics_gpu.json'), 'w'), indent=1)
ok = (len(D) >= 0.8 * len(frames) and sum(1 for d in D if d['classes']) > 0
      and n_int >= 0.8 * (len(frames) - 1) and len(objs) > 0)
print('[gpu] RESULT: %s' % ('PASS' if ok else 'FAIL'))
