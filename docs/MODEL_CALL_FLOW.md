# 模型调用流程（orderCorners / NMS 不是模型调用）

## 1. 一句话
- `session.Run()` 才是模型推理；
- `orderCorners()` 只是四点排序；
- `NMSBoxes()` 只是候选去重。

## 2. 完整顺序

### 2.1 启动时：加载模型（只做一次）
```cpp
Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "armor_nn");
Ort::SessionOptions opt;
opt.SetIntraOpNumThreads(1);
Ort::Session session(env, model_path.c_str(), opt);   // 模型加载
```
位置：`OnnxDetector` 构造函数。

### 2.2 每帧：预处理
```cpp
// letterbox 到 640x480，pad=124
float scale = std::min(640.f / bgr.cols, 480.f / bgr.rows);
int nw = round(bgr.cols * scale), nh = round(bgr.rows * scale);
int pad_x = (640 - nw) / 2, pad_y = (480 - nh) / 2;

cv::Mat canvas(480, 640, CV_8UC3, cv::Scalar(124,124,124));
cv::resize(bgr, canvas(cv::Rect(pad_x, pad_y, nw, nh)), cv::Size(nw, nh));

// BGR->RGB, /255, HWC->CHW
std::vector<float> input(3*480*640);
...
```
位置：`OnnxDetector::detect()` 开头。

### 2.3 模型推理（真正的调用）
```cpp
std::array<int64_t,4> shape{1,3,480,640};
auto mem = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
auto tensor = Ort::Value::CreateTensor<float>(
    mem, input.data(), input.size(), shape.data(), 4);

const char* in_names[]  = { input_name_.c_str() };
const char* out_names[] = { output_name_.c_str() };

auto outputs = session.Run(                 // ← 模型在这里被调用
    Ort::RunOptions{nullptr}, in_names, &tensor, 1, out_names, 1);

float* out = outputs[0].GetTensorMutableData<float>();  // 1x21x6300
```

### 2.4 解码
```cpp
for (int i = 0; i < 6300; ++i) {
    // 颜色：行 0–2
    int color = 0; float cs = out[0*6300 + i];
    if (out[1*6300+i] > cs) { color = 1; cs = out[1*6300+i]; }
    if (out[2*6300+i] > cs) { color = 2; cs = out[2*6300+i]; }
    if (cs < color_thres) continue;

    // 编号：行 4–12
    int num = 0; float ns = out[4*6300 + i];
    for (int k = 1; k < 9; ++k)
        if (out[(4+k)*6300+i] > ns) { ns = out[(4+k)*6300+i]; num = k; }
    if (ns < number_thres) continue;

    // 角点：行 13–20，还原到原图
    cv::Point2f p[4];
    for (int k = 0; k < 4; ++k) {
        float x = out[(13+2*k)*6300 + i];
        float y = out[(14+2*k)*6300 + i];
        p[k] = { (x - pad_x) / scale, (y - pad_y) / scale };
    }
```

### 2.5 后处理（不是模型调用）
```cpp
    orderCorners(p);                 // 四点排序：TL,TR,BR,BL
    boxes.push_back(bbox(p));
    scores.push_back(cs);
}

std::vector<int> keep;
cv::dnn::NMSBoxes(boxes, scores, 0.5, 0.45, keep);  // 去重
```

## 3. 职责表
| 代码 | 作用 | 调用模型？ |
|---|---|---|
| `Ort::Session(...)` | 加载模型 | ❌（只加载） |
| `session.Run(...)` | 前向推理 | ✅ |
| 解码循环 | 21×6300 → 颜色/编号/四点 | ❌ |
| `orderCorners` | 四点排序 | ❌ |
| `NMSBoxes` | 候选去重 | ❌ |

## 4. 常见误解
| 误解 | 实际 |
|---|---|
| `orderCorners` 是模型的一部分 | 纯几何排序 |
| `NMS` 会再跑一次网络 | 不会，只比较框 |
| 每帧都创建 `Ort::Session` | 只在构造时创建一次 |
| 解码就是模型 | 解码是读输出张量 |

## 5. 代码位置
- 预处理/推理/解码/NMS：`include/final_text/detector_interface.hpp` → `OnnxDetector::detect()`
- 节点调用：`src/detect_node_nn.cpp` → `detector_->detect(bgr, armors)`

## 6. 一句话总结
> 模型调用只有 `session.Run()` 一行；
> `orderCorners` 和 `NMS` 是拿到 1×21×6300 之后的整理工作。
