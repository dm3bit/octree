#!/usr/bin/env python3
"""Paired medians, with speedup defined as upstream/native."""
import csv
import sys
from pathlib import Path
from collections import defaultdict
from statistics import median

if len(sys.argv) != 2:
    sys.exit(f"Usage: {sys.argv[0]} <result-prefix>")

prefix = Path(sys.argv[1])
def path(suffix):
    return Path(str(prefix) + '-' + suffix + '.csv')
def paired(suffix, keys):
    groups = defaultdict(dict)
    with path(suffix).open(newline='') as f:
        for row in csv.DictReader(f):
            key = tuple(row[k] for k in keys)
            pair = groups[key].setdefault(row['repeat'], {})
            if row['variant'] in pair:
                raise ValueError(f'Duplicate: {key}')
            pair[row['variant']] = row
    if not groups:
        raise ValueError(f"No measurements in {path(suffix)}")
    for key, pairs in groups.items():
        native, upstream, speedups = [], [], []
        for repeat, pair in pairs.items():
            if set(pair) != {'native', 'upstream'}:
                raise ValueError(f'Incomplete or unexpected pair: {key}, repeat {repeat}')
            a, b = pair['native'], pair['upstream']
            if a.get('iterations') != b.get('iterations'):
                raise ValueError(f'Unequal batch sizes: {key}')
            iterations = int(a.get('iterations', 1))
            native_elapsed = int(a['elapsed_ns'])
            upstream_elapsed = int(b['elapsed_ns'])
            if min(iterations, native_elapsed, upstream_elapsed) <= 0:
                raise ValueError(f'Nonpositive timing or iteration count: {key}, repeat {repeat}')
            x = native_elapsed / iterations
            y = upstream_elapsed / iterations
            native.append(x); upstream.append(y); speedups.append(y/x)
        yield key,a,b,median(native),median(upstream),median(speedups),len(pairs)
with path('construction-summary').open('w',newline='') as f:
    w=csv.writer(f)
    w.writerow(['distribution','entities','native_ns','upstream_ns','paired_speedup','repeats','native_nodes','upstream_nodes','native_used_bytes','native_allocated_bytes','native_object_bytes','upstream_object_bytes'])
    for key,a,b,x,y,r,n in paired('construction',('distribution','entities')):
        w.writerow([*key,x,y,r,n,a['nodes'],b['nodes'],a['used_tree_bytes'],a['allocated_tree_bytes'],a['object_bytes'],b['object_bytes']])
scenes=defaultdict(list)
with path('cameras').open('w',newline='') as f:
    w=csv.writer(f)
    w.writerow(['distribution','entities','frustum_type','camera','native_ns','upstream_ns','paired_speedup','repeats','native_visible','upstream_visible','differing_ids'])
    for key,a,b,x,y,r,n in paired('queries',('distribution','entities','frustum_type','camera')):
        diff=int(a['differing_ids'])
        w.writerow([*key,x,y,r,n,a['native_visible'],a['upstream_visible'],diff])
        scenes[key[:3]].append((x,y,r,diff))
with path('query-summary').open('w',newline='') as f:
    w=csv.writer(f)
    w.writerow(['distribution','entities','frustum_type','cameras','exact_cameras','differing_ids','median_paired_speedup','sequence_speedup','native_sum_ns','upstream_sum_ns'])
    for key, rows in scenes.items():
        x=sum(r[0] for r in rows); y=sum(r[1] for r in rows)
        w.writerow([*key,len(rows),sum(r[3]==0 for r in rows),sum(r[3] for r in rows),median(r[2] for r in rows),y/x,x,y])
print(f'Summarized {sum(map(len,scenes.values()))} camera/scene pairs')
