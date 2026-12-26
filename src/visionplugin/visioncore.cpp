#include "visioncore.h"

#include <QtMath>
#include <QVector>
#include <QPainter>
#include <QRect>
#include <QVarLengthArray>
#include <cmath>
#include <cstring>

// ==================================================================
// Calibration
// ==================================================================
void Calibration::setSimple(double mx, double my, const QPointF &off, bool flipY)
{
    m_mmPerPxX = mx;
    m_mmPerPxY = my;
    m_camOffset = off;
    m_flipY = flipY;
}

QPointF Calibration::pixelToMachineSimple(const QPointF &px, const QSize &frameSize) const
{
    // 以帧中心为相机光轴原点
    double cx = double(frameSize.width()) / 2.0;
    double cy = double(frameSize.height()) / 2.0;
    double dx = (px.x() - cx) * m_mmPerPxX;
    double dy = (px.y() - cy) * m_mmPerPxY;
    if (m_flipY) dy = -dy;   // 图像 Y 向下，机床 Y 向上
    return QPointF(dx + m_camOffset.x(), dy + m_camOffset.y());
}

QPointF Calibration::machineToPixelSimple(const QPointF &mc, const QSize &frameSize) const
{
    double cx = double(frameSize.width()) / 2.0;
    double cy = double(frameSize.height()) / 2.0;
    double dx = mc.x() - m_camOffset.x();
    double dy = mc.y() - m_camOffset.y();
    if (m_flipY) dy = -dy;
    return QPointF(cx + dx / m_mmPerPxX, cy + dy / m_mmPerPxY);
}

int Calibration::addPoint(const QPointF &pixel, const QPointF &machine)
{
    CalibrationPoint p;
    p.pixel = pixel;
    p.machine = machine;
    m_points.append(p);
    m_valid = false;
    return m_points.size();
}

bool Calibration::compute()
{
    const int n = m_points.size();
    if (n < 3) { m_valid = false; return false; }

    // 最小二乘拟合: mx = a*px + b*py + c ; my = d*px + e*py + f
    // 正规方程 3x3
    double Sx=0, Sy=0, Sx2=0, Sy2=0, Sxy=0;
    double Su1x=0, Su1y=0, Su2x=0, Su2y=0;
    for (int i = 0; i < n; ++i) {
        double x = m_points[i].pixel.x();
        double y = m_points[i].pixel.y();
        double u1 = m_points[i].machine.x();
        double u2 = m_points[i].machine.y();
        Sx += x; Sy += y; Sx2 += x*x; Sy2 += y*y; Sxy += x*y;
        Su1x += u1*x; Su1y += u1*y;
        Su2x += u2*x; Su2y += u2*y;
    }

    // 解 3x3: [Sx2 Sxy Sx; Sxy Sy2 Sy; Sx Sy n] * [a b c] = [Su1x Su1y sumU1]
    double sumU1=0, sumU2=0;
    for (int i=0;i<n;++i){ sumU1+=m_points[i].machine.x(); sumU2+=m_points[i].machine.y(); }

    // 高斯消元解 3x3（带部分主元）
    auto solve3 = [&](double Ax,double Ay,double Az_unused,
                      double Bx,double By,double Bz,
                      double Cx,double Cy,double Cz,
                      double dx_,double dy_,double dz_,
                      double &ox,double &oy,double &oz)->bool {
        Q_UNUSED(Az_unused)
        double m[3][4] = {{Ax,Ay,Az_unused,dx_},{Bx,By,Bz,dy_},{Cx,Cy,Cz,dz_}};
        m[0][2]=Az_unused;
        for (int col=0; col<3; ++col) {
            int pv=col; double best=std::fabs(m[col][col]);
            for (int r=col+1;r<3;++r) if (std::fabs(m[r][col])>best){best=std::fabs(m[r][col]);pv=r;}
            if (best<1e-12) return false;
            if (pv!=col) for(int k=0;k<4;++k){double t=m[col][k];m[col][k]=m[pv][k];m[pv][k]=t;}
            double piv=m[col][col];
            for(int k=0;k<4;++k) m[col][k]/=piv;
            for(int r=0;r<3;++r) if(r!=col){double fa=m[r][col]; for(int k=0;k<4;++k) m[r][k]-=fa*m[col][k];}
        }
        ox=m[0][3]; oy=m[1][3]; oz=m[2][3];
        return true;
    };

    double a,b,c, d,e,f;
    if (!solve3(Sx2,Sxy,Sx,  Sxy,Sy2,Sy,  Sx,Sy,(double)n,  Su1x,Su1y,sumU1,  a,b,c)) { m_valid=false; return false; }
    if (!solve3(Sx2,Sxy,Sx,  Sxy,Sy2,Sy,  Sx,Sy,(double)n,  Su2x,Su2y,sumU2,  d,e,f)) { m_valid=false; return false; }

    m_m[0][0]=a; m_m[0][1]=b; m_t[0]=c;
    m_m[1][0]=d; m_m[1][1]=e; m_t[1]=f;

    // 逆变换（像素 = Minv * 机器 + Tinv）
    double det = a*e - b*d;
    if (std::fabs(det) < 1e-12) { m_valid = false; return false; }
    m_mInv[0][0] =  e/det; m_mInv[0][1] = -b/det;
    m_mInv[1][0] = -d/det; m_mInv[1][1] =  a/det;
    m_tInv[0] = -(m_mInv[0][0]*c + m_mInv[0][1]*f);
    m_tInv[1] = -(m_mInv[1][0]*c + m_mInv[1][1]*f);

    // RMS 误差
    double s = 0;
    for (int i=0;i<n;++i) {
        QPointF pr = pixelToMachine(m_points[i].pixel);
        double ddx = pr.x()-m_points[i].machine.x();
        double ddy = pr.y()-m_points[i].machine.y();
        s += ddx*ddx + ddy*ddy;
    }
    m_rms = std::sqrt(s / n);
    m_valid = true;
    return true;
}

QPointF Calibration::pixelToMachine(const QPointF &px) const
{
    return QPointF(m_m[0][0]*px.x() + m_m[0][1]*px.y() + m_t[0],
                   m_m[1][0]*px.x() + m_m[1][1]*px.y() + m_t[1]);
}

QPointF Calibration::machineToPixel(const QPointF &mc) const
{
    return QPointF(m_mInv[0][0]*mc.x() + m_mInv[0][1]*mc.y() + m_tInv[0],
                   m_mInv[1][0]*mc.x() + m_mInv[1][1]*mc.y() + m_tInv[1]);
}

QPointF Calibration::toMachine(const QPointF &px, const QSize &frameSize) const
{
    if (m_valid) return pixelToMachine(px);
    return pixelToMachineSimple(px, frameSize);
}

QPointF Calibration::toPixel(const QPointF &mc, const QSize &frameSize) const
{
    if (m_valid) return machineToPixel(mc);
    return machineToPixelSimple(mc, frameSize);
}

QVariantMap Calibration::save() const
{
    QVariantMap m;
    m["mmPerPixelX"] = m_mmPerPxX;
    m["mmPerPixelY"] = m_mmPerPxY;
    m["camOffsetX"]  = m_camOffset.x();
    m["camOffsetY"]  = m_camOffset.y();
    m["flipY"]       = m_flipY;
    QVariantList pts;
    for (const auto &p : m_points) {
        QVariantMap pm;
        pm["px"] = p.pixel.x();  pm["py"] = p.pixel.y();
        pm["mx"] = p.machine.x(); pm["my"] = p.machine.y();
        pts.append(pm);
    }
    m["points"] = pts;
    return m;
}

void Calibration::load(const QVariantMap &m)
{
    m_mmPerPxX = m.value("mmPerPixelX", 0.05).toDouble();
    m_mmPerPxY = m.value("mmPerPixelY", 0.05).toDouble();
    m_camOffset = QPointF(m.value("camOffsetX", 0.0).toDouble(),
                          m.value("camOffsetY", 0.0).toDouble());
    m_flipY = m.value("flipY", true).toBool();
    m_points.clear();
    QVariantList pts = m.value("points").toList();
    for (const auto &v : pts) {
        QVariantMap pm = v.toMap();
        addPoint(QPointF(pm.value("px").toDouble(), pm.value("py").toDouble()),
                 QPointF(pm.value("mx").toDouble(), pm.value("my").toDouble()));
    }
    if (m_points.size() >= 3) compute();
}

// ==================================================================
// FeatureDetector
// ==================================================================
QImage FeatureDetector::toGray(const QImage &img)
{
    if (img.isNull()) return QImage();
    if (img.format() == QImage::Format_Grayscale8) return img;
    return img.convertToFormat(QImage::Format_Grayscale8);
}

// ---- 圆检测：环形梯度投票 + 圆度校验 ----
QVector<CircleFeature> FeatureDetector::detectCircles(const QImage &img,
                                                       int minRadius, int maxRadius,
                                                       double minScore, int maxCount,
                                                       bool darkOnLight)
{
    QVector<CircleFeature> result;
    QImage g = toGray(img);
    if (g.isNull()) return result;

    const int W = g.width(), H = g.height();
    if (W < 16 || H < 16) return result;
    if (maxRadius > qMin(W, H) / 2) maxRadius = qMin(W, H) / 2;
    if (minRadius < 2) minRadius = 2;
    if (minRadius > maxRadius) return result;

    const uchar *bits = g.constBits();
    const int bpl = g.bytesPerLine();

    auto pix = [&](int x, int y)->uchar {
        if (x < 0 || y < 0 || x >= W || y >= H) return 0;
        return bits[y * bpl + x];
    };

    // Sobel 梯度幅值图
    QVector<quint16> mag(W * H);
    int maxMag = 1;
    for (int y = 1; y < H - 1; ++y) {
        for (int x = 1; x < W - 1; ++x) {
            int gx = -1*int(pix(x-1,y-1)) + 1*int(pix(x+1,y-1))
                     -2*int(pix(x-1,y))   + 2*int(pix(x+1,y))
                     -1*int(pix(x-1,y+1)) + 1*int(pix(x+1,y+1));
            int gy = -1*int(pix(x-1,y-1)) - 2*int(pix(x,y-1)) - 1*int(pix(x+1,y-1))
                     +1*int(pix(x-1,y+1)) + 2*int(pix(x,y+1)) + 1*int(pix(x+1,y+1));
            int m = std::abs(gx) + std::abs(gy);
            if (m > 765) m = 765;
            mag[y * W + x] = quint16(m);
            if (m > maxMag) maxMag = m;
        }
    }

    const int edgeThresh = qMax(60, maxMag / 4);   // 边缘阈值

    // 半径范围内做累加器投票（步长 2 加速）
    const int rSteps = qMax(8, maxRadius - minRadius + 1);
    QVector<QVector<int>> acc(rSteps);
    for (int i = 0; i < rSteps; ++i) acc[i].assign(W * H, 0);

    const int NDIR = 36;
    QVarLengthArray<double, 36> cs(NDIR), sn(NDIR);
    for (int i = 0; i < NDIR; ++i) {
        double a = i * 2.0 * M_PI / NDIR;
        cs[i] = std::cos(a); sn[i] = std::sin(a);
    }

    for (int y = minRadius + 1; y < H - minRadius - 1; y += 2) {
        for (int x = minRadius + 1; x < W - minRadius - 1; x += 2) {
            if (mag[y * W + x] < edgeThresh) continue;
            for (int ri = 0; ri < rSteps; ++ri) {
                int r = minRadius + ri;
                for (int i = 0; i < NDIR; ++i) {
                    int ax = x + int(r * cs[i] + 0.5);
                    int ay = y + int(r * sn[i] + 0.5);
                    if (ax < 0 || ay < 0 || ax >= W || ay >= H) continue;
                    acc[ri][ay * W + ax] += 1;
                }
            }
        }
    }

    // 找局部极大
    struct Cand { int x, y, r, votes; };
    QVector<Cand> cands;
    const int needVotes = qMax(6, NDIR / 4);
    for (int ri = 0; ri < rSteps; ++ri) {
        int r = minRadius + ri;
        const QVector<int> &a = acc[ri];
        for (int y = r + 2; y < H - r - 2; ++y) {
            for (int x = r + 2; x < W - r - 2; ++x) {
                int v = a[y * W + x];
                if (v < needVotes) continue;
                bool loc = true;
                for (int dy = -2; dy <= 2 && loc; ++dy)
                    for (int dx = -2; dx <= 2; ++dx)
                        if (a[(y+dy) * W + (x+dx)] > v) { loc = false; break; }
                if (!loc) continue;
                cands.append({x, y, r, v});
            }
        }
    }

    // 按票数排序，做非极大抑制（距离）
    std::sort(cands.begin(), cands.end(), [](const Cand &a, const Cand &b) {
        return a.votes > b.votes;
    });

    const int maxVotes = cands.isEmpty() ? 1 : cands.first().votes;
    for (const auto &cd : cands) {
        if (result.size() >= maxCount) break;
        double score = double(cd.votes) / double(maxVotes);
        if (score < minScore) continue;

        // 圆度校验：环上边缘一致性
        int hit = 0, tot = 0;
        for (int i = 0; i < NDIR; ++i) {
            int ax = cd.x + int(cd.r * cs[i]);
            int ay = cd.y + int(cd.r * sn[i]);
            if (ax < 1 || ay < 1 || ax >= W - 1 || ay >= H - 1) continue;
            tot++;
            int avg = 0, cnt = 0;
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx) { avg += pix(ax+dx, ay+dy); cnt++; }
            avg /= qMax(1, cnt);
            int ctr = pix(cd.x, cd.y);
            if (darkOnLight ? (avg < ctr - 12) : (avg > ctr + 12)) hit++;
        }
        if (tot < 12) continue;
        double circularity = double(hit) / double(tot);
        score = score * 0.6 + circularity * 0.4;
        if (score < minScore) continue;

        // 亚像素精修
        QPointF ref = QPointF(cd.x, cd.y);
        double ss = 0;
        if (refineByCircularSymmetry(img, ref, cd.r, ref, ss, 8, darkOnLight) && ss > 0.3)
            score = qMin(1.0, score * 0.7 + ss * 0.3);

        // 去重
        bool dup = false;
        for (const auto &e : result) {
            if (std::hypot(e.center.x()-ref.x(), e.center.y()-ref.y()) < qMax(8.0, cd.r * 0.8)) { dup = true; break; }
        }
        if (dup) continue;

        CircleFeature f;
        f.center = ref;
        f.radius = cd.r;
        f.score  = score;
        result.append(f);
    }

    std::sort(result.begin(), result.end(), [](const CircleFeature &a, const CircleFeature &b) {
        return a.score > b.score;
    });
    return result;
}

bool FeatureDetector::refineByCircularSymmetry(const QImage &img,
                                               const QPointF &approx, int radius,
                                               QPointF &refined, double &score,
                                               int maxIter, bool darkOnLight)
{
    QImage g = toGray(img);
    if (g.isNull() || radius < 2) return false;
    const int W = g.width(), H = g.height();
    const uchar *bits = g.constBits();
    const int bpl = g.bytesPerLine();

    // 双线性采样
    auto sample = [&](double x, double y)->double {
        if (x < 0 || y < 0 || x >= W - 1 || y >= H - 1) return -1.0;
        int x0 = int(x), y0 = int(y);
        double fx = x - x0, fy = y - y0;
        const uchar *r0 = bits + y0 * bpl;
        const uchar *r1 = bits + (y0 + 1) * bpl;
        double v = r0[x0]*(1-fx)*(1-fy) + r0[x0+1]*fx*(1-fy)
                 + r1[x0]*(1-fx)*fy     + r1[x0+1]*fx*fy;
        return v;
    };

    const int NDIR = 36;
    QVarLengthArray<double,36> cs(NDIR), sn(NDIR);
    for (int i = 0; i < NDIR; ++i) {
        double a = i * 2.0 * M_PI / NDIR;
        cs[i] = std::cos(a); sn[i] = std::sin(a);
    }

    QPointF c = approx;
    double bestWeight = 0;
    QPointF bestCenter = c;

    for (int iter = 0; iter < maxIter; ++iter) {
        double sx = 0, sy = 0, sw = 0;
        for (int i = 0; i < NDIR; ++i) {
            double x1 = c.x() + radius * cs[i], y1 = c.y() + radius * sn[i];
            double x2 = c.x() - radius * cs[i], y2 = c.y() - radius * sn[i];
            double g1 = sample(x1, y1), g2 = sample(x2, y2);
            if (g1 < 0 || g2 < 0) continue;
            double w = std::fabs(g1 - g2);          // 对比度权重
            if (w < 3.0) continue;
            sx += ((x1 + x2) / 2.0) * w;
            sy += ((y1 + y2) / 2.0) * w;
            sw += w;
        }
        if (sw < 1e-3) break;
        QPointF nc(sx / sw, sy / sw);
        if (std::hypot(nc.x() - c.x(), nc.y() - c.y()) < 0.05) { c = nc; break; }
        if (sw > bestWeight) { bestWeight = sw; bestCenter = c; }
        c = nc;
    }

    // 评分：环上灰度一致性
    double sum = 0, sum2 = 0; int n = 0;
    for (int i = 0; i < NDIR; ++i) {
        double v = sample(c.x() + radius*cs[i], c.y() + radius*sn[i]);
        if (v < 0) continue;
        sum += v; sum2 += v*v; n++;
    }
    double conf = 0;
    if (n > 8) {
        double mean = sum / n;
        double var  = sum2 / n - mean*mean;
        double stdv = std::sqrt(qMax(0.0, var));
        conf = qBound(0.0, stdv / 60.0, 1.0);     // 环上对比越强越可信
    }
    refined = c;
    score = conf;
    return true;
}

QVector<TemplateMatch> FeatureDetector::matchTemplate(const QImage &src,
                                                      const QImage &templ,
                                                      double threshold,
                                                      double corrRatio,
                                                      int maxCount)
{
    QVector<TemplateMatch> result;
    QImage s = toGray(src), t = toGray(templ);
    if (s.isNull() || t.isNull()) return result;
    const int SW = s.width(), SH = s.height();
    const int TW = t.width(), TH = t.height();
    if (TW < 4 || TH < 4 || TW > SW || TH > SH) return result;

    const uchar *sb = s.constBits(), *tb = t.constBits();
    const int sbpl = s.bytesPerLine(), tbpl = t.bytesPerLine();

    // 模板均值
    double tsum = 0;
    for (int y = 0; y < TH; ++y) { const uchar *r = tb + y*tbpl; for (int x=0;x<TW;++x) tsum += r[x]; }
    const double tmean = tsum / double(TW*TH);
    double tden = 0;
    for (int y = 0; y < TH; ++y) { const uchar *r = tb + y*tbpl; for (int x=0;x<TW;++x) { double d=r[x]-tmean; tden+=d*d; } }
    if (tden < 1e-6) return result;

    // 积分图，加速窗口均值
    QVector<double> ii(SW * SH);
    for (int y = 0; y < SH; ++y) {
        double row = 0;
        const uchar *r = sb + y*sbpl;
        for (int x = 0; x < SW; ++x) {
            row += r[x];
            ii[y*SW + x] = (y ? ii[(y-1)*SW + x] : 0) + row;
        }
    }
    auto rectSum = [&](int x0, int y0, int w, int h)->double {
        int x1 = x0 + w - 1, y1 = y0 + h - 1;
        double A = (x0>0&&y0>0) ? ii[(y0-1)*SW + (x0-1)] : 0;
        double B = y0>0 ? ii[(y0-1)*SW + x1] : 0;
        double C = x0>0 ? ii[y1*SW + (x0-1)] : 0;
        double D = ii[y1*SW + x1];
        return D - B - C + A;
    };

    const int maxX = SW - TW, maxY = SH - TH;
    QVector<float> score((maxX + 1) * (maxY + 1));
    double gmax = -1e9;
    int gmaxIdx = 0;

    for (int y = 0; y <= maxY; ++y) {
        for (int x = 0; x <= maxX; ++x) {
            double smean = rectSum(x, y, TW, TH) / double(TW*TH);
            double num = 0, sden = 0;
            for (int ty = 0; ty < TH; ++ty) {
                const uchar *sr = sb + (y+ty)*sbpl + x;
                const uchar *tr = tb + ty*tbpl;
                for (int tx = 0; tx < TW; ++tx) {
                    double sv = sr[tx] - smean;
                    double tv = tr[tx] - tmean;
                    num += sv * tv;
                    sden += sv * sv;
                }
            }
            double den = std::sqrt(sden * tden);
            float ncc = den > 1e-6 ? float(num / den) : 0.f;
            int idx = y*(maxX+1) + x;
            score[idx] = ncc;
            if (ncc > gmax) { gmax = ncc; gmaxIdx = idx; }
        }
    }

    if (gmax < threshold) return result;
    double dynThresh = qMax(threshold, corrRatio * gmax);

    // 局部极大值 + 距离抑制
    const int Wn = maxX + 1, Hn = maxY + 1;
    struct M { int idx; float v; };
    QVector<M> loc;
    for (int y = 1; y < Hn - 1; ++y) {
        for (int x = 1; x < Wn - 1; ++x) {
            float v = score[y*Wn + x];
            if (v < dynThresh) continue;
            bool locmax = true;
            for (int dy = -1; dy <= 1 && locmax; ++dy)
                for (int dx = -1; dx <= 1; ++dx)
                    if (score[(y+dy)*Wn + (x+dx)] > v) { locmax = false; break; }
            if (locmax) loc.append({y*Wn + x, v});
        }
    }
    std::sort(loc.begin(), loc.end(), [](const M &a, const M &b){ return a.v > b.v; });

    const int minDist = qMax(TW, TH) / 2;
    for (const auto &m : loc) {
        if (result.size() >= maxCount) break;
        int x = m.idx % Wn, y = m.idx / Wn;
        QPointF c(x + TW/2.0, y + TH/2.0);
        bool dup = false;
        for (const auto &e : result)
            if (std::hypot(e.center.x()-c.x(), e.center.y()-c.y()) < minDist) { dup = true; break; }
        if (dup) continue;
        TemplateMatch tm;
        tm.topLeft = QPointF(x, y);
        tm.center  = c;
        tm.score   = m.v;
        tm.size    = QSize(TW, TH);
        result.append(tm);
    }
    return result;
}

QPointF FeatureDetector::detectCentroid(const QImage &img, bool darkTarget,
                                        const QRect &rect, double &outStrength)
{
    outStrength = 0;
    QImage g = toGray(img);
    if (g.isNull()) return QPointF(-1, -1);
    QRect r = rect.isNull() ? QRect(0, 0, g.width(), g.height()) : rect.intersected(QRect(0,0,g.width(),g.height()));
    if (r.isEmpty()) return QPointF(-1, -1);

    const uchar *bits = g.constBits();
    const int bpl = g.bytesPerLine();

    // 阈值：Otsu 简化版（均值）
    double sum = 0; int cnt = 0;
    for (int y = r.top(); y <= r.bottom(); ++y) {
        const uchar *row = bits + y*bpl;
        for (int x = r.left(); x <= r.right(); ++x) { sum += row[x]; cnt++; }
    }
    if (!cnt) return QPointF(-1,-1);
    double mean = sum / cnt;

    double sx = 0, sy = 0, sw = 0;
    for (int y = r.top(); y <= r.bottom(); ++y) {
        const uchar *row = bits + y*bpl;
        for (int x = r.left(); x <= r.right(); ++x) {
            double v = row[x];
            bool isTarget = darkTarget ? (v < mean - 10) : (v > mean + 10);
            if (!isTarget) continue;
            double w = darkTarget ? (mean - v) : (v - mean);
            sx += x * w; sy += y * w; sw += w;
        }
    }
    if (sw < 1e-6) return QPointF(-1, -1);
    outStrength = sw / cnt;
    return QPointF(sx / sw, sy / sw);
}

// ==================================================================
// VisionPainter
// ==================================================================
void VisionPainter::drawCircles(QPainter &p, const QVector<CircleFeature> &cs, const QColor &c)
{
    QPen pen(c, 2);
    p.setPen(pen);
    p.setBrush(Qt::NoBrush);
    for (const auto &f : cs) {
        p.drawEllipse(f.center, f.radius, f.radius);
        drawMarker(p, f.center, qMax(6.0, f.radius * 0.35), c);
    }
}

void VisionPainter::drawMatches(QPainter &p, const QVector<TemplateMatch> &ms, const QColor &c)
{
    QPen pen(c, 2);
    p.setPen(pen);
    p.setBrush(Qt::NoBrush);
    for (const auto &m : ms) {
        p.drawRect(QRectF(m.topLeft, QSizeF(m.size.width(), m.size.height())));
        drawMarker(p, m.center, 8, QColor(220, 0, 0));
    }
}

void VisionPainter::drawMarker(QPainter &p, const QPointF &c, double size, const QColor &c2)
{
    QPen pen(c2, 2);
    p.setPen(pen);
    p.drawLine(QPointF(c.x() - size, c.y()), QPointF(c.x() + size, c.y()));
    p.drawLine(QPointF(c.x(), c.y() - size), QPointF(c.x(), c.y() + size));
    p.setBrush(Qt::NoBrush);
    p.drawEllipse(c, size * 0.6, size * 0.6);
}

void VisionPainter::drawCross(QPainter &p, const QPointF &c, double len, const QColor &c2)
{
    QPen pen(c2, 1);
    p.setPen(pen);
    p.drawLine(QPointF(c.x() - len, c.y()), QPointF(c.x() + len, c.y()));
    p.drawLine(QPointF(c.x(), c.y() - len), QPointF(c.x(), c.y() + len));
}

