# 现场验收模拟题（10–15 分钟）

> 先自己答，再对照“要点”。顺序：数据流 → 坐标系 → 参数 → 失败原因 → 代码。

## A. 数据流（10）
1. 相机到 `/ft/detection` 完整链路？
   要点：compressed → BGR → 分色 → 灯条 → 配对 → PnP → 锁定/平滑 → 发布。
2. 一条 launch 起哪些节点？
   要点：检测、跟踪、static TF、RViz、rqt_image_view、rqt_reconfigure。
3. 检测和跟踪为什么分开？
   要点：检测只管当前帧，跟踪做跨帧滤波/预测；换 NN 不动跟踪。
4. Detections 和 Track 字段区别？
   要点：数组/帧内 id vs tracking/velocity/position_predict。
5. 时间戳用哪个？
   要点：图像 stamp；不用 now()。
6. TF 父子 frame？
   要点：camera_info.frame_id → armor_v3。
7. 为什么加静态 TF？
   要点：camera2_optical_frame → hk_camera_ca，RViz 可显示。
8. 一帧多板怎么选？
   要点：锁定（预测+比例），兜底最正对。
9. 丢检后？
   要点：predict、tracking=false；>0.5s 删除。
10. 调试图？
    要点：/ft/debug/image，禁止 imshow。

## B. 坐标系与数学（8）
11. 装甲板坐标系？
    要点：原点板中心，x 右、y 下、z 前，右手系，米。
12. 四点取哪、顺序？
    要点：灯条边缘上下角点；TL→TR→BR→BL。
13. 为什么用 Wb×bH？
    要点：灯条长不是板高，用板体尺寸避免 z 偏大。
14. PnP 方法？
    要点：IPPE，失败退 ITERATIVE。
15. rvec→四元数？
    要点：Rodrigues→R→Matrix3x3→Quaternion。
16. 单目为何能测距？
    要点：已知尺寸+四点解 tvec；尺寸错 z 错。
17. 重投影误差？
    要点：四点投回图像，>10px 说明几何有问题。
18. yaw 是什么？
    要点：绕竖直轴偏航角，表示装甲板朝向。

## C. 参数（10）
19. q_pos/q_vel/r_pos？
    要点：Kalman 噪声；q 大信观测，r 大信预测。
20. T？
    要点：提前量，predict=position+v*T，0.1s。
21. assoc_gate？
    要点：关联门限（米），太大错、太小丢。
22. lost_time_thresh？
    要点：超时删轨迹，0.5s。
23. lock_gate_px/lock_ratio_tol？
    要点：相邻帧锁定位移/比例门限。
24. min_area/bar_v_min/hsv_sv_min？
    要点：面积、灯条亮度、HSV 饱和度下限。
25. ratio_s_max？
    要点：大小板分界，约 3.0。
26. z_min/z_max？
    要点：PnP 有效距离。
27. nms/color/number 阈值？
    要点：NN 去重 IoU 0.45、颜色/编号 0.5。
28. YAML 与 cfg 关系？
    要点：YAML 启动值；cfg 在线调并同步成员。

## D. 失败原因（8）
29. 过曝？
    要点：灯条糊、轮廓大；调曝光/dyn_v_min，v3 白场兜底。
30. 地面反光？
    要点：底部高亮；guard_y_ratio 屏蔽。
31. 框在两板间跳？
    要点：多板/两车；锁定门限；NN 更稳但仍会跳。
32. z 跳？
    要点：远距、正对弱约束；中值/锁定/z_max。
33. 跟踪断？
    要点：丢检>0.5s、门限紧、dt 异常。
34. 预测飞？
    要点：速度尖峰/T 大；predict_cap、Q/R。
35. NN 漏检？
    要点：阈值/曝光/远距/遮挡；看 score。
36. 旋转模型为何没赢？
    要点：换板污染圆拟合；低速差是实现差异。

## E. 代码（8）
37. imageCallback 第一段？
    要点：等 camera_info、尺寸、cv_bridge、NN 分支。
38. colorSegment 输出？
    要点：colored/seg_mask/hsv_full/v_chan。
39. 配对否决？
    要点：dx/dy/角度、ratio、四边形、重投影。
40. 锁定状态？
    要点：lock_left_/center_/pred_/ratio_。
41. Kalman dt 来源？
    要点：两帧图像时间戳差。
42. 为什么发数组？
    要点：一帧多板，id 帧内唯一。
43. session.Run 在哪？
    要点：OnnxDetector::detect；orderCorners/NMS 是后处理。
44. 训练模型能用吗？
    要点：13 行 vs 21 行，不兼容。

## F. 进阶（5）
45. 旋转状态量？
    要点：车体中心、相位、角速度、半径。
46. 圆拟合？
    要点：Kasa 最小二乘。
47. 跨 2π？
    要点：atan2(sinΔ, cosΔ)。
48. 残差门限？
    要点：不可信退回直线。
49. 多板关联不用帧内 id？
    要点：id 每帧重排，用预测+门限。

## G. 现场操作（6）
50. `roslaunch final_text test_vision.launch mode:=tradition`
51. `roslaunch final_text test_vision.launch mode:=nn`
52. `rostopic hz /ft/detection`；`rostopic echo -n1 /ft/detection`
53. `rosrun tf tf_echo hk_camera_ca armor_v3`
54. `rosrun dynamic_reconfigure dynparam set /vision_node_v3 blue_h_min 120`
55. `rosbag record -O run.bag /ft/detection /ft/track`

## H. 陷阱（3）
56. orderCorners 是模型的一部分吗？
    不是，几何排序；模型调用是 session.Run。
57. 为什么不用 now() 做 dt？
    图像有延迟，now() 把延迟算进 dt。
58. 为什么 z 随板尺寸变？
    PnP 用尺寸解深度。

## 30 秒模板
> 输入 → 中间量 → 输出 → 失败会怎样 → 参数怎么调。
