#!/usr/bin/env python3
"""统计 /ft/detection[_nn] 的编号分布与帧内一致性。
用法: python3 scripts/eval_number_stats.py /tmp/nn_rot.bag /ft/detection_nn
"""
import sys, collections, rosbag
from ft_msgs.msg import Detections

path = sys.argv[1]
topic = sys.argv[2] if len(sys.argv) > 2 else '/ft/detection_nn'
bag = rosbag.Bag(path)
hist = collections.Counter()
frames = 0
single = 0
multi_same = 0
multi_diff = 0
for _, msg, _ in bag.read_messages(topics=[topic]):
    if not msg.detections:
        continue
    frames += 1
    nums = [d.number for d in msg.detections]
    for n in nums:
        hist[n] += 1
    if len(set(nums)) == 1:
        if len(nums) == 1:
            single += 1
        else:
            multi_same += 1
    else:
        multi_diff += 1
bag.close()
print('frames with detections:', frames)
print('number histogram  :', dict(sorted(hist.items())))
print('single det        :', single)
print('multi, same number:', multi_same)
print('multi, diff number:', multi_diff)
if frames:
    print('frame consistency : %.1f%%' % (100.0 * (single + multi_same) / frames))
