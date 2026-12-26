#include "visionoverlay.h"

#include <QPainter>
#include <QMouseEvent>

VisionOverlay::VisionOverlay(QWidget *parent) : QWidget(parent)
{
    setAttribute(Qt::WA_NoSystemBackground, true);
    setAttribute(Qt::WA_TranslucentBackground, true);
}

void VisionOverlay::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);

    const double w = width();
    const double h = height();
    if (w < 1.0 || h < 1.0) return;

    // --- 识别结果：模板匹配框 ---
    if (m_showMatches && !m_matches.isEmpty()) {
        VisionPainter::drawMatches(p, m_matches, QColor(0, 200, 0));
    }

    // --- 识别结果：圆 / 孔 ---
    if (m_showCircles && !m_circles.isEmpty()) {
        VisionPainter::drawCircles(p, m_circles, QColor(0, 220, 0));
        // 最佳圆显示机器坐标文字（由外部设置 tooltip 不直观，这里画序号）
        QFont f = p.font();
        f.setPointSize(qMax(7, f.pointSize() - 1));
        p.setFont(f);
        for (int i = 0; i < m_circles.size(); ++i) {
            QPointF c = m_circles[i].center;
            p.setPen(QColor(255, 255, 0));
            p.drawText(QRectF(c.x() + 8, c.y() - 14, 60, 14),
                       QString("#%1 %2px").arg(i + 1).arg(m_circles[i].radius, 0, 'f', 1));
        }
    }

    // --- ROI ---
    if (m_showRoi && !m_roi.isNull() && m_roi.isValid()) {
        p.setPen(QPen(QColor(255, 160, 0), 1, Qt::DashLine));
        p.setBrush(Qt::NoBrush);
        p.drawRect(m_roi);
    }

    // --- 十字线（瞄具）---
    if (m_aimVisible) {
        QPointF c(m_aimPos.x() * w, m_aimPos.y() * h);
        const double len = qMax(4.0, double(m_aimSize) / 2.0);
        QPen pen(m_aimColor, m_aimLw, Qt::SolidLine);
        p.setPen(pen);
        p.setBrush(Qt::NoBrush);
        p.drawLine(QPointF(0,      c.y()), QPointF(w,      c.y()));
        p.drawLine(QPointF(c.x(), 0),      QPointF(c.x(),  h));
        p.drawEllipse(c, len, len);
        // 中心留空小圆，便于对准
        p.setPen(QPen(m_aimColor, m_aimLw));
        p.drawEllipse(c, qMax(2.0, len * 0.4), qMax(2.0, len * 0.4));
    }
}

void VisionOverlay::mousePressEvent(QMouseEvent *e)
{
    QPointF p = e->localPos();
    QPointF norm(p.x() / qMax(1.0, double(width())), p.y() / qMax(1.0, double(height())));
    m_aimPos = QPointF(qBound(0.0, norm.x(), 1.0), qBound(0.0, norm.y(), 1.0));
    update();
    emit aimPositionChanged(m_aimPos);
}

void VisionOverlay::mouseMoveEvent(QMouseEvent *e)
{
    if (!(e->buttons() & Qt::LeftButton)) return;
    QPointF p = e->localPos();
    QPointF norm(p.x() / qMax(1.0, double(width())), p.y() / qMax(1.0, double(height())));
    m_aimPos = QPointF(qBound(0.0, norm.x(), 1.0), qBound(0.0, norm.y(), 1.0));
    update();
    emit aimPositionChanged(m_aimPos);
}
