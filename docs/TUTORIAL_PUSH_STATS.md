# 教程：推送 / 编号统计

## 一、推送本地提交 + tag
```bash
git status
git log --oneline origin/main..HEAD
git push origin main
git tag -f vision-final-test-submit
git push -f origin vision-final-test-submit

git rev-parse --short HEAD
git rev-list -n1 vision-final-test-submit
```

## 二、编号统计
```bash
rosbag record -O /tmp/nn_num.bag --duration=20 \
  /ft/detection_nn /hk_camera/image_raw/compressed /hk_camera/camera_info
python3 scripts/make_number_review.py /tmp/nn_num.bag /tmp/review /ft/detection_nn 5
python3 scripts/eval_number_accuracy.py /tmp/review/review.csv
```
