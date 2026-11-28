#!/usr/bin/env python3
"""从 bag 抽帧生成编号人工核对表。

用法:
  python3 scripts/make_number_review.py /tmp/num.bag /tmp/review /ft/detection_nn 5
参数: bag、输出目录、检测话题、每几帧取一帧
输出:
  /tmp/review/frame_000.jpg ...
  /tmp/review/review.csv  (frame,pred_number,pred_z,truth)
"""
import os, sys, csv, rosbag
from cv_bridge import CvBridge
from ft_msgs.msg import Detections


def main():
    bag_path = sys.argv[1] if len(sys.argv) > 1 else '/tmp/num.bag'
    out = sys.argv[2] if len(sys.argv) > 2 else '/tmp/review'
    det_topic = sys.argv[3] if len(sys.argv) > 3 else '/ft/detection_nn'
    stride = int(sys.argv[4]) if len(sys.argv) > 4 else 5
    os.makedirs(out, exist_ok=True)
    bridge = CvBridge()

    bag = rosbag.Bag(bag_path)
    images, dets = [], []
    for topic, msg, _ in bag.read_messages(
            topics=[det_topic, '/hk_camera/image_raw/compressed']):
        t = msg.header.stamp.to_sec()
        if topic == det_topic:
            if msg.detections:
                dets.append((t, msg))
        else:
            images.append((t, msg))
    bag.close()

    images.sort(key=lambda x: x[0])
    rows = []
    for i, (t, det) in enumerate(dets):
        if i % stride:
            continue
        # 找时间最近的图像
        best = min(images, key=lambda im: abs(im[0] - t)) if images else None
        if best is None or abs(best[0] - t) > 0.1:
            continue
        img = bridge.compressed_imgmsg_to_cv2(best[1], 'bgr8')
        name = 'frame_%03d.jpg' % (i // stride)
        cv2.imwrite(os.path.join(out, name), img)
        d = det.detections[0]
        rows.append((name, d.number, round(d.pose.position.z, 2), ''))

    with open(os.path.join(out, 'review.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['frame', 'pred_number', 'pred_z', 'truth'])
        w.writerows(rows)
    print('saved', len(rows), 'frames to', out)


if __name__ == '__main__':
    import cv2
    main()
