# Candle 视觉模块（十字线 + 相机↔主轴换算 + 特征识别）

纯 Qt5（Widgets）实现，**不依赖 OpenCV**，不会新增任何 DLL。
适用：Candle v11.11 官方源码（Denvi-Candle-0c28124）。

## 文件

| 文件 | 作用 |
|---|---|
| `visioncore.h/.cpp` | 标定换算（简化模型 + 最小二乘仿射）、圆检测、圆对称性亚像素精修、模板匹配(NCC)、质心、绘制辅助 |
| `visionoverlay.h/.cpp` | 覆盖层：红色十字线（可拖动）+ 圆/匹配框/ROI 绘制 |
| `visionwidget.h/.cpp` | 总调度：attach 到画面 QLabel，每帧 onFrame()，产出 featureLocated(像素, 机器坐标, 分数) |

## 重要发现（v11.11 官方源码）

官方 **已经有十字线**，在相机插件里：
- `src/designerplugins/cameraplugin/overlay.h/.cpp`（aimPosition / aimSize / aimLineWidth / aimColor）
- `src/candleplugins/camera/`（script.js + widget.ui，JS 插件）

所以：
- **如果你只是想要十字线**：在 Camera 插件设置里改 aim 颜色/线宽即可（默认黑色，改成红色）。
- **缺的是：坐标换算 + 特征识别** → 用本模块。

## 两种接法

### 接法 A：独立 Qt Widgets 小程序（先验证算法，推荐第一步）
单独建 qmake 工程，把 3 个 .cpp 加进去，用 QCamera/QVideoInput 或一张图片喂 onFrame()。

### 接法 B：合进 Candle（最终目标）

1. 把 `src/visionplugin/` 整个目录拷到 Candle 源码 `src/candle/vision/`。
2. 在 `src/candle/CMakeLists.txt` 的源文件列表加入：
   ```
   vision/visioncore.cpp
   vision/visionoverlay.cpp
   vision/visionwidget.cpp
   ```
   （确保 `set(CMAKE_AUTOMOC ON)`）
3. 在你现有的 Camera 面板代码里（你本地是 C++ 版 camerawidget）：
   ```cpp
   #include "vision/visionwidget.h"
   // 成员：
   VisionWidget *m_vision{nullptr};

   // 初始化（画面 QLabel 建好后）：
   m_vision = new VisionWidget(this);
   m_vision->attach(ui->imageLabel);              // 你的画面控件
   connect(m_vision, &VisionWidget::featureLocated, this, [this](QPointF px, QPointF mc, double score){
       ui->statusbar->showMessage(QString("特征 像素(%1,%2) 机器(%3,%4) 分%5")
           .arg(px.x(),0,'f',1).arg(py.y... // 自行按你的成员写
       );
   });
   // 每帧新图：
   m_vision->onFrame(frame);
   ```
4. 标定流程（9 点或 ≥3 点）：
   - 把十字线拖到画面上的特征点（或移动机床让特征落到十字线）
   - 读取 **Machine Position**（MPos，不是 WPos）
   - `m_vision->addCalibrationPointFromAim(QPointF(mx, my));`
   - 采满 ≥3 点后 `m_vision->computeCalibration();` 看 `calibrationRms()`（建议 <0.1mm）
5. 保存/加载：
   ```cpp
   QVariantMap m = m_vision->calibration().save();   // 用 QSettings 存
   m_vision->calibration().load(m);
   ```

## 对刀 / 找正闭环（示例）

```cpp
connect(m_vision, &VisionWidget::featureLocated, this, [&](QPointF px, QPointF mc, double s){
    if (s < 0.7) return;
    // mc 即为特征点的机床坐标；把工件原点设到这里：
    sendGcode(QString("G10 L2 P1 X%1 Y%2").arg(mc.x(),0,'f',3).arg(mc.y(),0,'f',3));
});
```

## 参数默认值

- 简化模型：0.05 mm/px，flipY=true（图像 Y 向下，机床 Y 向上）
- 圆检测：r 5..120 px，minScore 0.35，暗圆亮底
- 模板匹配：threshold 0.70，corrRatio 0.85

## 已知限制

- 仿射变换不能校正透视（相机装歪时边缘误差大）；标定时 Z 高度/焦距需固定。
- 圆检测为梯度投票，密集小圆可能漏检；可调 minRadius/maxRadius。
- 未做 GPU/OpenCV 加速，640x480 下单帧约几十 ms（够用）。
- 本模块数学部分（仿射求解/逆变换）已通过构造数据自检；Qt 部分未在 Qt 环境编译，请先单独编译验证。
