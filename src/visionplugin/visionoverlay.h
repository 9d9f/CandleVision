// This file is a part of "Candle" application.
// Overlay: draws crosshair (aim) + detected features on top of camera frame.
#ifndef VISIONOVERLAY_H
#define VISIONOVERLAY_H

#include <QWidget>
#include "visioncore.h"

class VisionOverlay : public QWidget
{
    Q_OBJECT
    // 十字线（与官方 cameraplugin 的 aim* 属性命名保持一致，便于互换）
    Q_PROPERTY(QPointF aimPosition READ aimPosition WRITE setAimPosition)
    Q_PROPERTY(int     aimSize     READ aimSize     WRITE setAimSize)
    Q_PROPERTY(int     aimLineWidth READ aimLineWidth WRITE setAimLineWidth)
    Q_PROPERTY(int     aimColor    READ aimColor    WRITE setAimColor)
    Q_PROPERTY(bool    aimVisible  READ aimVisible  WRITE setAimVisible)
    // 识别结果
    Q_PROPERTY(bool    showCircles READ showCircles WRITE setShowCircles)
    Q_PROPERTY(bool    showMatches READ showMatches WRITE setShowMatches)
    Q_PROPERTY(bool    showRoi     READ showRoi     WRITE setShowRoi)

public:
    explicit VisionOverlay(QWidget *parent = nullptr);

    // --- aim ---
    void    setAimPosition(QPointF p) { m_aimPos = p; update(); }
    QPointF aimPosition() const { return m_aimPos; }
    void    setAimSize(int s)   { m_aimSize = s; update(); }
    int     aimSize() const     { return m_aimSize; }
    void    setAimLineWidth(int w) { m_aimLw = w; update(); }
    int     aimLineWidth() const{ return m_aimLw; }
    void    setAimColor(int c)  { m_aimColor = QColor::fromRgb(c); update(); }
    void    setAimColor(const QColor &c) { m_aimColor = c; update(); }
    int     aimColor() const    { return m_aimColor.rgb(); }
    void    setAimVisible(bool v) { m_aimVisible = v; update(); }
    bool    aimVisible() const  { return m_aimVisible; }

    // --- 显示开关 ---
    void setShowCircles(bool v) { m_showCircles = v; update(); }
    bool showCircles() const { return m_showCircles; }
    void setShowMatches(bool v) { m_showMatches = v; update(); }
    bool showMatches() const { return m_showMatches; }
    void setShowRoi(bool v) { m_showRoi = v; update(); }
    bool showRoi() const { return m_showRoi; }

    // --- 结果输入（由 VisionWidget 灌入）---
    void setCircles(const QVector<CircleFeature> &v) { m_circles = v; update(); }
    void setMatches(const QVector<TemplateMatch> &v) { m_matches = v; update(); }
    void setRoi(const QRectF &r) { m_roi = r; update(); }

signals:
    void aimPositionChanged(QPointF p);

protected:
    void paintEvent(QPaintEvent *e) override;
    void mousePressEvent(QMouseEvent *e) override;
    void mouseMoveEvent(QMouseEvent *e) override;

private:
    QPointF m_aimPos{0.5, 0.5};   // 归一化 0..1
    int     m_aimSize = 20;
    int     m_aimLw   = 1;
    QColor  m_aimColor{220, 0, 0};
    bool    m_aimVisible = true;

    bool    m_showCircles = true;
    bool    m_showMatches = true;
    bool    m_showRoi     = true;

    QVector<CircleFeature> m_circles;
    QVector<TemplateMatch> m_matches;
    QRectF m_roi;
};

#endif // VISIONOVERLAY_H
