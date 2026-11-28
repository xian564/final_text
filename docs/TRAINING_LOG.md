# NN 训练记录（CPU，练习集）

## 环境
- torch 2.4.1+cpu
- torchvision 0.19.1+cpu
- ultralytics 8.4.220
- `PYTHONPATH=/tmp/ai`，`MPLBACKEND=Agg`
- 设备：CPU，无 GPU

## 数据
- `practice/`：20 帧（16 train / 4 val），伪标签
- 每帧 YOLO pose：`cls cx cy w h x1 y1 ... x4 y4`

## 训练
```bash
export MPLBACKEND=Agg
PYTHONPATH=/tmp/ai python3 - <<'PY'
from ultralytics import YOLO
m = YOLO("yolov8n-pose.yaml")     # 从零开始，避免下载权重
m.train(data="practice/data.yaml", epochs=5, imgsz=320,
        batch=4, workers=0, device="cpu")
PY
```

## 结果
```
5 epochs 完成
best.pt / last.pt 6.1MB
验证：mAP50 = 0（20 帧、5 epoch、从零训练，正常）
Speed: 11.5ms inference / image (CPU)
```

## 导出
```bash
m.export(format="onnx", imgsz=[480,640], opset=12, simplify=True)
# best.onnx 13MB
```

## 关键：协议不兼容
```
训练模型输出： 1 x 13 x 6300
作业模型输出： 1 x 21 x 6300
```
原因：
- 标准 YOLO pose：`4 + nc(1) + 8 = 13`；
- 作业模型是**自定义头**：颜色 4 + 编号 9 + 关键点 8 = 21。

## 结论
- 训练/导出流程已跑通；
- 但**不能用这个 13 行模型替换 `armor_allfp32.onnx`**；
- 要复现作业模型，需要自定义 head（4 色 + 9 编号）和对应数据集。

## 真训练要什么
1. 自定义 head（或拿到原训练代码）；
2. 几百张以上、多场景；
3. 人工校验标签；
4. GPU 更快，但 CPU 也能跑。
