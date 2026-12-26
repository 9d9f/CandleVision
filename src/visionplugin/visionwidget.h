// This file is a part of "Candle" application.
// VisionWidget: 在 QLabel/任意宿主上挂 VisionOverlay，完成
//   帧 -> 灰度 -> 特征识别 -> 机器坐标 -> 信号
// 纯 Qt 实现，不依赖 OpenCV。
#ifndef VISIONWIDGET_H
#define VISIONWIDGET_H

#include <QObject>
#include <QImage>
#include <QPointF>
#include <QSize>
#include <QRectF>
#include <QVector>
#include <QVariantMap>

#include "visioncore.h"

#include "visionoverlay.h"     // ✅ 替掉前置声明
class QWidget;

class VisionWidget : public QObject
{
    Q_OBJECT
    Q_PROPERTY(bool enabled READ enabled WRITE setEnabled)
    Q_PROPERTY(QPointF aimPosition READ aimPosition WRITE setAimPosition)

public:
    explicit VisionWidget(QObject *parent = nullptr);
    ~VisionWidget() override;

    // --- 挂载：把覆盖层贴到显示画面的控件上（通常是 QLabel）---
    void attach(QWidget *host);

    // --- 每帧调用：传入当前画面（BGR888/RGB888/灰度均可）---
    void onFrame(const QImage &frame);

    // --- 模式 ---
    enum Mode { Off, Circle, Template, Centroid };
    void setMode(Mode m) { m_mode = m; }
    Mode mode() const { return m_mode; }

    bool enabled() const { return m_enabled; }
    void setEnabled(bool v);

    QPointF VisionWidget::aimPosition() const
{
    return m_overlay ? m_overlay->aimPosition() : QPointF(0.5, 0.5);
}

void VisionWidget::setAimPosition(QPointF p)
{
    if (m_overlay) m_overlay->setAimPosition(p);
}

    // --- 标定 ---
    Calibration &calibration() { return m_cal; }
    // 在“当前十字线位置”记录一个标定点（machine = 机床坐标 MPos）
    int  addCalibrationPointFromAim(const QPointF &machine);
    void clearCalibration() { m_cal.clearPoints(); }
    bool computeCalibration() { return m_cal.compute(); }
    double calibrationRms() const { return m_cal.rmsError(); }
    // 像素（相对帧）-> 机器坐标（自动用仿射/简化模型）
    QPointF pixelToMachine(const QPointF &px) const { return m_cal.toMachine(px, m_frameSize); }
    QPointF machineToPixel(const QPointF &mc) const { return m_cal.toPixel(mc, m_frameSize); }

    // --- 模板 ---
    void setTemplate(const QImage &t) { m_tpl = t; }
    void grabTemplateFromAim(const QImage &frame, int size = 48);

    // --- 参数 ---
    void setCircleParams(int minR, int maxR, double minScore = 0.35);
    void setTemplateParams(double threshold = 0.70, double corrRatio = 0.85);

    QSize frameSize() const { return m_frameSize; }
    QVector<CircleFeature> lastCircles() const { return m_circles; }
    QVector<TemplateMatch> lastMatches() const { return m_matches; }

signals:
    // 识别到最佳特征（像素 + 机器坐标）。无标定时 machine == pixel
    void featureLocated(QPointF pixel, QPointF machine, double score);
    void circlesDetected(int count);
    void matchesDetected(int count);
    void calibrationUpdated(int pointCount, double rmsMm);

private:
    void relayout();
    void process(const QImage &gray);

    QWidget       *m_host{nullptr};
    VisionOverlay *m_overlay{nullptr};

    bool  m_enabled{true};
    Mode  m_mode{Circle};

    QSize  m_frameSize;
    QImage m_tpl;
    QImage m_lastFrame;

    int    m_minR{5}, m_maxR{120};
    double m_minScore{0.35};
    double m_tplThreshold{0.70}, m_tplCorrRatio{0.85};

    Calibration  m_cal;
    QVector<CircleFeature> m_circles;
    QVector<TemplateMatch> m_matches;
};

#endif // VISIONWIDGET_H
