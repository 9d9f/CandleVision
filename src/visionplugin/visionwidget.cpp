#include "visionwidget.h"
#include "visionoverlay.h"

#include <QWidget>
#include <QLabel>
#include <QPainter>
#include <QDebug>
#include <QRectF>

VisionWidget::VisionWidget(QObject *parent) : QObject(parent)
{
    m_cal.setSimple(0.05, 0.05, QPointF(0, 0), true);
}

VisionWidget::~VisionWidget()
{
    if (m_overlay) m_overlay->deleteLater();
}

void VisionWidget::attach(QWidget *host)
{
    if (!host) return;
    if (m_host && m_host != host && m_overlay) {
        m_overlay->setParent(nullptr);
        m_overlay->deleteLater();
        m_overlay = nullptr;
    }
    m_host = host;
    if (!m_overlay) {
        m_overlay = new VisionOverlay(m_host);
        connect(m_overlay, &VisionOverlay::aimPositionChanged, this, [this](QPointF) {
            // 十字线移动后，识别结果立即刷新
            Q_UNUSED(p);
            if (m_enabled && !m_lastFrame.isNull()) process(m_lastFrame);
        });
    }
    relayout();
    m_overlay->show();
    m_overlay->raise();
}

void VisionWidget::relayout()
{
    if (!m_overlay || !m_host) return;
    m_overlay->setGeometry(m_host->rect());
}

QImage FEATURE_GRAY_CURRENT_HELPER;

void VisionWidget::setEnabled(bool v)
{
    m_enabled = v;
    if (m_overlay) { m_overlay->setVisible(v); m_overlay->raise(); }
    if (!v) { m_circles.clear(); m_matches.clear(); }
}

void VisionWidget::onFrame(const QImage &frame)
{
    if (frame.isNull()) return;
    m_frameSize = frame.size();
    m_lastFrame = frame;
    relayout();
    if (!m_enabled) return;
    process(frame);
}

void VisionWidget::process(const QImage &graySrc)
{
    if (!m_overlay) return;
    QImage g = FeatureDetector::toGray(graySrc);
    if (g.isNull()) return;

    m_circles.clear();
    m_matches.clear();
    if (g.size() != m_frameSize) m_frameSize = g.size();

    if (m_mode == Circle || m_mode == Centroid) {
        m_circles = FeatureDetector::detectCircles(g, m_minR, m_maxR, m_minScore, 20, true);
        emit circlesDetected(m_circles.size());
    }

    if (m_mode == Template && !m_tpl.isNull()) {
        QImage t = FeatureDetector::toGray(m_tpl);
        m_matches = FeatureDetector::matchTemplate(g, t, m_tplThreshold, m_tplCorrRatio, 10);
        emit matchesDetected(m_matches.size());
    }

    m_overlay->setCircles(m_circles);
    m_overlay->setMatches(m_matches);

    // 选最佳特征：优先模板匹配，其次圆
    QPointF bestPx(-1, -1);
    double  bestScore = -1;
    if (!m_matches.isEmpty()) { bestPx = m_matches.first().center; bestScore = m_matches.first().score; }
    else if (!m_circles.isEmpty()) { bestPx = m_circles.first().center; bestScore = m_circles.first().score; }
    else if (m_mode == Centroid) {
        double st = 0;
        QPointF c = FeatureDetector::detectCentroid(g, true, QRectF(m_overlay->aimPosition().x()*g.width()-40,
                                                                    m_overlay->aimPosition().y()*g.height()-40,
                                                                    80, 80).toRect(), st);
        if (c.x() >= 0 && st > 0.05) { bestPx = c; bestScore = st; }
    }

    if (bestPx.x() >= 0) {
        QPointF mc = m_cal.toMachine(bestPx, m_frameSize);
        emit featureLocated(bestPx, mc, bestScore);
    }
}

int VisionWidget::addCalibrationPointFromAim(const QPointF &machine)
{
    if (!m_overlay) return 0;
    QPointF px(m_overlay->aimPosition().x() * qMax(1, m_frameSize.width()),
               m_overlay->aimPosition().y() * qMax(1, m_frameSize.height()));
    int n = m_cal.addPoint(px, machine);
    emit calibrationUpdated(n, m_cal.rmsError());
    return n;
}

void VisionWidget::grabTemplateFromAim(const QImage &frame, int size)
{
    if (!m_overlay || frame.isNull()) return;
    QPointF c(m_overlay->aimPosition().x() * frame.width(), m_overlay->aimPosition().y() * frame.height());
    QRect r(int(c.x() - size / 2), int(c.y() - size / 2), size, size);
    m_tpl = frame.copy(r.intersected(frame.rect()));
}

void VisionWidget::setCircleParams(int minR, int maxR, double minScore)
{
    m_minR = minR; m_maxR = maxR; m_minScore = minScore;
}

void VisionWidget::setTemplateParams(double threshold, double corrRatio)
{
    m_tplThreshold = threshold; m_tplCorrRatio = corrRatio;
}
