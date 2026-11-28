#!/usr/bin/env python3
"""读取人工核对表 review.csv，算编号准确率/混淆矩阵。
truth 为空的行忽略。
"""
import csv, sys, collections

path = sys.argv[1] if len(sys.argv) > 1 else '/tmp/review/review.csv'
rows = []
with open(path) as f:
    for r in csv.DictReader(f):
        if r.get('truth', '').strip() == '':
            continue
        rows.append((int(r['pred_number']), int(r['truth'])))

if not rows:
    print('no labeled rows'); raise SystemExit

ok = sum(1 for p, t in rows if p == t)
print('labeled frames:', len(rows))
print('correct       :', ok)
print('accuracy      : %.1f%%' % (100.0 * ok / len(rows)))

conf = collections.Counter((t, p) for p, t in rows)
print('confusion (truth -> pred):')
for (t, p), c in sorted(conf.items()):
    print('  %d -> %d : %d' % (t, p, c))
