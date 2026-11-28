# 人工抽帧算编号准确率：流程

## 0. 要做什么
1. 从 bag 里抽 20–30 帧；
2. 人工看每帧装甲板上的数字，填到 CSV 的 `truth` 列；
3. 用脚本算准确率/混淆矩阵。

## 1. 录一段带图 + 检测的 bag
```bash
rosbag play bag/red_4.bag --clock -l
rosrun final_text detect_node_nn _model_path:=/root/catkin_ws/bag/armor_allfp32.onnx
rosbag record -O /tmp/num.bag --duration=20 \
  /ft/detection_nn /hk_camera/image_raw/compressed
```
必须同时录**图像**和**检测**，否则抽不出图。

## 2. 自动抽帧 + 生成核对表
```bash
source /opt/ros/noetic/setup.bash
source /root/catkin_ws/devel/setup.bash

python3 /root/catkin_ws/src/final_text/scripts/make_number_review.py \
  /tmp/num.bag /tmp/review /ft/detection_nn 5
```
参数：
| 参数 | 含义 |
|---|---|
| `/tmp/num.bag` | 输入 bag |
| `/tmp/review` | 输出目录 |
| `/ft/detection_nn` | 检测话题 |
| `5` | 每 5 帧取 1 帧 |

输出：
```
/tmp/review/frame_000.jpg ...
/tmp/review/review.csv
```
CSV：
```
frame,pred_number,pred_z,truth
frame_000.jpg,4,4.25,
frame_001.jpg,4,5.01,
```

## 3. 人工填 truth
1. 打开 `/tmp/review/`；
2. 用图片查看器逐张看；
3. 看装甲板上的数字（1–5/6–8）；
4. 在 `review.csv` 的 `truth` 列填真实编号；
5. 看不清/无装甲板：留空（脚本会跳过）或填 0。

建议：
- 抽 20–30 帧即可；
- 覆盖远/近/不同角度；
- 不要只取同一秒的连续帧。

## 4. 算准确率
```bash
python3 /root/catkin_ws/src/final_text/scripts/eval_number_accuracy.py \
  /tmp/review/review.csv
```
输出：
```
labeled frames: 10
correct       : 10
accuracy      : 100.0%
confusion (truth -> pred):
  4 -> 4 : 10
```
字段：
- `labeled frames`：填了 truth 的帧数；
- `correct`：pred == truth；
- `accuracy`：correct / labeled；
- `confusion`：真实→预测的计数。

## 5. 不写代码的手动法
1. `rosrun rqt_image_view rqt_image_view`；
2. 看到一帧就截图（PrtSc），命名 `f001.png`；
3. 记录画面里的真实编号 + 检测编号；
4. 最后人工数正确数。

缺点：慢、容易漏；推荐脚本法。

## 6. 抽样建议
| 场景 | 建议帧数 |
|---|---|
| 远距 | 5–8 |
| 近距 | 5–8 |
| 斜角/旋转 | 5–8 |
| 遮挡/低照 | 3–5 |
| 合计 | 20–30 |

## 7. 常见问题
| 问题 | 原因/解决 |
|---|---|
| `saved 0 frames` | bag 没录图像，或检测/图像时间差 >0.1s |
| CSV 里 pred 全是 0 | 模型没加载/阈值过高 |
| 图片太大 | 1440×1080 正常，看缩略图即可 |
| truth 填错 | 以画面数字为准，不要看 pred |

## 8. 一句话
> 抽帧脚本负责“出图 + 填预测”，你只负责“看图填真实编号”，
> 最后脚本算准确率和混淆矩阵。
