// This file is a part of "Candle" application.
// Vision core: calibration + feature detection. Pure Qt, no OpenCV.
#ifndef VISIONCORE_H
#define VISIONCORE_H

#include <QPointF>
#include <QPoint>
#include <QVector>
#include <QImage>
#include <QVariantList>
#include <QColor>
#include <QSize>

// ------------------------------------------------------------------
// 标定点：图像像素 <-> 机器坐标
// ------------------------------------------------------------------
struct CalibrationPoint {
    QPointF pixel;    // 图像像素（已含 zoom/mirror 变换前的“原始帧像素”）
    QPointF machine;  // 机床坐标 mm（取 Machine Position，非 Work）
};

// ------------------------------------------------------------------
// 识别结果
// ------------------------------------------------------------------
struct CircleFeature {
    QPointF center;   // 像素
    double  radius;   // 像素
    double  score;    // 圆度/对称性置信度 0..1
};

struct TemplateMatch {
    QPointF topLeft;  // 像素
    QPointF center;   // 像素
    double  score;    // 0..1
    QSize   size;
};

// ------------------------------------------------------------------
// 坐标换算：相机 <-> 主轴
// ------------------------------------------------------------------
// 模型 A：简化（相机装正时够用）
//   机器 = 像素 * mmPerPixel * 方向修正 + 偏心
// 模型 B：最小二乘仿射（>=3 标定点，推荐）
//   机器 = M * 像素 + T   (M 为 2x2，含旋转/缩放/Y翻转)
class Calibration
{
public:
    // --- 简化模型 ---
    void   setSimple(double mmPerPixelX, double mmPerPixelY,
                     const QPointF &cameraOffset, bool flipY = true);
    QPointF pixelToMachineSimple(const QPointF &px, const QSize &frameSize) const;
    QPointF machineToPixelSimple(const QPointF &mc, const QSize &frameSize) const;

    double  mmPerPixelX() const { return m_mmPerPxX; }
    double  mmPerPixelY() const { return m_mmPerPxY; }
    QPointF cameraOffset() const { return m_camOffset; }
    bool    flipY() const { return m_flipY; }

    // --- 多点仿射模型 ---
    void    clearPoints() { m_points.clear(); m_valid = false; }
    int     addPoint(const QPointF &pixel, const QPointF &machine); // 返回当前点数
    int     pointCount() const { return m_points.size(); }
    QVector<CalibrationPoint> points() const { return m_points; }
    void    setPoints(const QVector<CalibrationPoint> &v) { m_points = v; m_valid = false; }

    // 计算仿射矩阵，成功返回 true（>=3 点）
    bool    compute();
    bool    isValid() const { return m_valid; }
    double  rmsError() const { return m_rms; }   // mm

    QPointF pixelToMachine(const QPointF &px) const;
    QPointF machineToPixel(const QPointF &mc) const;

    // 统一入口：若仿射有效用仿射，否则用简化模型
    QPointF toMachine(const QPointF &px, const QSize &frameSize) const;
    QPointF toPixel(const QPointF &mc, const QSize &frameSize) const;

    // 持久化
    QVariantMap save() const;
    void        load(const QVariantMap &m);

private:
    // 简化模型
    double  m_mmPerPxX = 0.05;
    double  m_mmPerPxY = 0.05;
    QPointF m_camOffset{0, 0};
    bool    m_flipY = true;

    // 仿射模型
    QVector<CalibrationPoint> m_points;
    double m_m[2][2] = {{1, 0}, {0, 1}};
    double m_t[2] = {0, 0};
    double m_mInv[2][2] = {{1, 0}, {0, 1}};
    double m_tInv[2] = {0, 0};
    bool   m_valid = false;
    double m_rms = 0.0;
};

// ------------------------------------------------------------------
// 特征识别
// ------------------------------------------------------------------
class FeatureDetector
{
public:
    // 圆/孔检测：梯度投票 + 圆度校验（纯 Qt，无需 OpenCV）
    static QVector<CircleFeature> detectCircles(const QImage &img,
                                                int minRadius = 5,
                                                int maxRadius = 120,
                                                double minScore = 0.35,
                                                int maxCount = 20,
                                                bool darkOnLight = true);

    // 圆对称性亚像素精定位（OpenPnP / mxv1_2 同款算法）
    // approx: 粗略圆心（像素）；radius: 搜索环半径（像素）
    static bool refineByCircularSymmetry(const QImage &img,
                                          const QPointF &approx, int radius,
                                          QPointF &refined, double &score,
                                          int maxIter = 12, bool darkOnLight = true);

    // 模板匹配：归一化互相关 + 局部极大值 + 双阈值（可多目标）
    static QVector<TemplateMatch> matchTemplate(const QImage &src,
                                                const QImage &templ,
                                                double threshold = 0.70,
                                                double corrRatio  = 0.85,
                                                int    maxCount   = 10);

    // 质心（暗目标或亮目标），rect 为搜索 ROI（空则全图）
    static QPointF detectCentroid(const QImage &img, bool darkTarget = true,
                                  const QRect &rect = QRect(),
                                  double &outStrength = nullptr);

    // 灰度化（内部使用，也提供给外部）
    static QImage toGray(const QImage &img);
};

// ------------------------------------------------------------------
// 绘制辅助
// ------------------------------------------------------------------
class VisionPainter
{
public:
    static void drawCircles(QPainter &p, const QVector<CircleFeature> &cs,
                            const QColor &c = QColor(0, 200, 0));
    static void drawMatches(QPainter &p, const QVector<TemplateMatch> &ms,
                            const QColor &c = QColor(0, 200, 0));
    static void drawMarker(QPainter &p, const QPointF &c, double size,
                           const QColor &c2 = QColor(220, 0, 0));
    static void drawCross(QPainter &p, const QPointF &c, double len,
                          const QColor &c2 = QColor(220, 0, 0));
};

#endif // VISIONCORE_H
