// 视觉模块独立测试程序（不需要摄像头/图片文件）
// 程序化生成一张带"圆孔+方块"的测试图 → 跑检测 → 打印结果 → 存图
#include "../src/visionplugin/visioncore.h"
#include <QCoreApplication>
#include <QImage>
#include <QPainter>
#include <QDebug>
#include <cmath>

static const double PI = 3.14159265358979323846;

// 生成测试图：灰底 + 3个圆孔(暗) + 1个亮方块 + 少量噪声
static QImage makeTestImage(int w, int h) {
    QImage img(w, h, QImage::Format_RGB888);
    img.fill(QColor(200, 200, 200));
    QPainter p(&img);
    p.setRenderHint(QPainter::Antialiasing, true);

    // 3 个暗圆孔（模拟零件孔位）
    const double cx[] = { 200, 500, 340 };
    const double cy[] = { 160, 200, 380 };
    const double r[]  = {  28,  22,  34 };
    for (int i = 0; i < 3; ++i) {
        p.setPen(QPen(QColor(40, 40, 40), 2));
        p.setBrush(QColor(60, 60, 60));
        p.drawEllipse(QPointF(cx[i], cy[i]), r[i], r[i]);
    }
    // 1 个亮方块（当模板目标）
    p.setPen(QPen(QColor(30, 30, 30), 2));
    p.setBrush(QColor(240, 240, 240));
    p.drawRect(QRectF(560, 340, 60, 60));
    p.end();

    // 轻度噪声
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            int n = (qrand() % 21) - 10;
            QColor c = img.pixelColor(x, y);
            img.setPixelColor(x, y, QColor(qBound(0, c.red()+n, 255),
                                           qBound(0, c.green()+n, 255),
                                           qBound(0, c.blue()+n, 255)));
        }
    return img;
}

int main(int argc, char *argv[]) {
    QCoreApplication a(argc, argv);
    qsrand(12345);

    qDebug() << "=== Candle 视觉模块 自检程序 ===";
    QImage frame = makeTestImage(640, 480);
    frame.save("test_frame.png");
    qDebug() << "测试图已保存: test_frame.png (" << frame.size() << ")";

    using namespace Vision;
    FeatureDetector det;

    // ---- 1. 圆检测 ----
    QVector<CircleFeature> circles = det.detectCircles(frame, 15, 60, 12, 50);
    qDebug() << "\n[圆检测] 找到" << circles.size() << "个圆:";
    for (int i = 0; i < circles.size(); ++i)
        qDebug().noquote() << QString("  #%1 中心=(%2, %3) r=%4 圆度=%5 对称分=%6")
            .arg(i).arg(circles[i].center.x(),0,'f',1).arg(circles[i].center.y(),0,'f',1)
            .arg(circles[i].radius,0,'f',1).arg(circles[i].circularity,0,'f',3)
            .arg(circles[i].symmetry,0,'f',3);

    // ---- 2. 质心(暗点) ----
    QPointF cen; double cs = 0;
    if (det.detectCentroid(frame, QRectF(150, 110, 120, 100), true, cen, cs))
        qDebug() << QString("\n[质心] ROI内暗区质心=(%1, %2) 强度=%3")
                        .arg(cen.x(),0,'f',1).arg(cen.y(),0,'f',1).arg(cs,0,'f',3);

    // ---- 3. 标定: 简化模型 + 多点仿射 ----
    Calibration cal;
    cal.setSimple(0.05, 0.05, QPointF(100, 200), true, 0.0);   // 0.05mm/px, 偏心(100,200), Y翻转
    QPointF mc = cal.toMachine(QPointF(320, 240), frame.size());
    qDebug() << QString("\n[简化标定] 画面中心(320,240) → 机械(%1, %2)  期望(116.000,188.000)")
                    .arg(mc.x(),0,'f',3).arg(mc.y(),0,'f',3);

    // 多点仿射：构造 9 个标定点(0.05mm/px, Y翻转, 旋转3°, 偏心(10,20))
    for (int i = 0; i < 9; ++i) {
        QPointF px((i % 3) * 120.0, (i / 3) * 120.0);
        double r = 3.0 * PI / 180.0;
        double dx = px.x() * 0.05, dy = -(px.y() * 0.05);
        QPointF mp(dx*cos(r)-dy*sin(r)+10, dx*sin(r)+dy*cos(r)+20);
        cal.addPoint(px, mp);
    }
    if (cal.compute()) {
        qDebug() << QString("[多点标定] 拟合成功 RMS误差=%1 mm  点数=%2")
                        .arg(cal.rmsError(),0,'f',4).arg(cal.pointCount());
        QPointF back = cal.machineToPixel(cal.toMachine(QPointF(123, 45), frame.size()));
        qDebug() << QString("[往返] 像素(123,45) → 机械 → 像素 = (%1, %2)")
                        .arg(back.x(),0,'f',2).arg(back.y(),0,'f',2);
        if (!circles.isEmpty()) {
            QPointF m = cal.toMachine(circles[0].center, frame.size());
            qDebug() << QString("[结果] 第1个孔 → 机械坐标 (%1, %2)mm  ← 可直接写 G54 对刀")
                            .arg(m.x(),0,'f',3).arg(m.y(),0,'f',3);
        }
    } else {
        qDebug() << "[多点标定] 拟合失败";
    }

    // ---- 4. 模板匹配(从图里抠一个方块当模板) ----
    QImage tpl = frame.copy(560, 340, 60, 60);
    QVector<TemplateMatch> ms = det.matchTemplate(frame, tpl, 0.80, 0.90, 100000);
    qDebug() << QString("\n[模板匹配] 找到%1处, 最佳得分=%2")
                    .arg(ms.size()).arg(ms.isEmpty()?0:ms.first().score,0,'f',3);

    qDebug() << "\n=== 自检结束 ===";
    return 0;
}
