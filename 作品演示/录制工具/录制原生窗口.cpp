// 原生 Qt 窗口录制器。输入是复现实验产生的 CSV；不重新计算或绘制轨迹。
#include "mainwindow.hpp"
#include "simulation_worker.hpp"

#include <QApplication>
#include <QComboBox>
#include <QEvent>
#include <QElapsedTimer>
#include <QFileInfo>
#include <QFont>
#include <QGuiApplication>
#include <QImage>
#include <QPainter>
#include <QPalette>
#include <QProcess>
#include <QStyleHints>
#include <QThread>
#include <QTimer>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <limits>

// 找到主窗口创建的真实回放线程，截住其墙钟定时器；随后每帧只发一次
// 原有的 20 ms tick。即使编码较慢，也不会丢帧、重复采样或更改回放时长。
class CaptureApplication final : public QApplication {
public:
    using QApplication::QApplication;
    std::atomic<SimulationWorker*> source{nullptr};
    QObject* view = nullptr;
    bool acceptSnapshots = false;
    bool notify(QObject* target, QEvent* e) override {
        if (e->type() == QEvent::Timer && qobject_cast<QTimer*>(target)) {
            if (auto* s = qobject_cast<SimulationWorker*>(target->parent())) {
                source.store(s); return true;
            }
        }
        // 回放前的在线控制器快照来自另一实验，不能混入回放轨迹。
        if (e->type() == QEvent::MetaCall && target == view && !acceptSnapshots) return true;
        return QApplication::notify(target, e);
    }
};

int main(int argc, char** argv) {
    if (argc != 4) { std::fprintf(stderr, "用法：录制器 输入.csv 输出.mp4 封面.png\n"); return 2; }
    const QString csv = QString::fromLocal8Bit(argv[1]);
    const QString video = QString::fromLocal8Bit(argv[2]);
    const QString poster = QString::fromLocal8Bit(argv[3]);
    if (!QFileInfo::exists(csv) || QFileInfo::exists(video) || QFileInfo::exists(poster)) {
        std::fprintf(stderr, "输入不存在或输出文件已存在。\n"); return 2;
    }
    constexpr int width=1920, height=1080, fps=50;
    qputenv("QT_SCALE_FACTOR","1");
    CaptureApplication app(argc, argv);
    app.setStyle("Fusion");
#if QT_VERSION >= QT_VERSION_CHECK(6, 8, 0)
    app.styleHints()->setColorScheme(Qt::ColorScheme::Dark);
#endif
    // 离屏平台没有桌面配色；只设置 Qt 标准控件的暗色调色板。
    QPalette palette=app.palette();
    palette.setColor(QPalette::Window,QColor("#222930"));
    palette.setColor(QPalette::WindowText,QColor("#edf1f3"));
    palette.setColor(QPalette::Base,QColor("#191e24"));
    palette.setColor(QPalette::AlternateBase,QColor("#232b34"));
    palette.setColor(QPalette::Text,QColor("#e3eaf0"));
    palette.setColor(QPalette::Button,QColor("#34404a"));
    palette.setColor(QPalette::ButtonText,QColor("#f0f3f5"));
    palette.setColor(QPalette::Highlight,QColor("#32819b"));
    palette.setColor(QPalette::HighlightedText,Qt::white);
    palette.setColor(QPalette::Disabled,QPalette::Text,QColor("#96a5b0"));
    palette.setColor(QPalette::Disabled,QPalette::ButtonText,QColor("#91a0ac"));
    app.setPalette(palette);
    app.setFont(QFont("Noto Sans CJK SC",11));
    MainWindow w;
    app.view=&w; w.resize(width,height); w.show();
    QElapsedTimer limit; limit.start();
    while (!app.source.load() && limit.elapsed() < 5000) {
        app.processEvents(); QThread::msleep(1);
    }
    auto* source=app.source.load();
    if (!source) { std::fprintf(stderr,"未找到原始 Qt 回放定时器。\n"); return 3; }
    auto workerCall = [source](auto fn) {
        return QMetaObject::invokeMethod(source, fn, Qt::BlockingQueuedConnection);
    };
    workerCall([&]{ for (auto* t:source->findChildren<QTimer*>()) t->stop(); });
    QCoreApplication::sendPostedEvents(&w,QEvent::MetaCall);
    app.acceptSnapshots=true;
    // 选择软件自带的速度页。XZ、YZ 的轨迹不另建窗口，左侧仍是原来的 XY 图。
    bool metricOK=false;
    for (auto* box : w.findChildren<QComboBox*>()) {
        for (int i=0; i<box->count(); ++i) {
            if (box->itemText(i)==QStringLiteral("速度") || box->itemData(i).toString()=="Velocity") {
                box->setCurrentIndex(i); metricOK=true; break;
            }
        }
    }
    w.setFocusPolicy(Qt::StrongFocus); w.setFocus(Qt::OtherFocusReason);
    if (!metricOK) { std::fprintf(stderr,"未找到应用自带的速度曲线。\n"); return 3; }
    double last = -1; int samples=0;
    QObject::connect(source, &SimulationWorker::snapshot_ready,&w,[&](const GuiSnapshot& s) {
        if (s.offline_replay) { last=s.time_s; ++samples; }
    },Qt::QueuedConnection);
    workerCall([&]{ source->load_replay_csv(csv); source->set_speed(1); source->set_running(true); });
    app.processEvents();
    if (last!=0.0 || samples!=1 || w.size() != QSize(width,height) || w.devicePixelRatioF()!=1.0) {
        std::fprintf(stderr,"回放初值或原生窗口尺寸不正确：%.9f, %d, %dx%d, DPR %.2f\n",
                     last,samples,w.width(),w.height(),w.devicePixelRatioF()); return 3;
    }
    QProcess enc;
    enc.setProcessChannelMode(QProcess::ForwardedErrorChannel);
    enc.start("ffmpeg", {"-hide_banner","-loglevel","error","-nostdin","-n","-f","rawvideo",
        "-pixel_format","bgra","-video_size","1920x1080","-framerate","50","-i","pipe:0",
        "-map","0:v:0","-an","-c:v","libx264","-threads","2","-preset","veryfast","-crf","15",
        "-pix_fmt","yuv420p","-movflags","+faststart",video},QIODevice::ReadWrite);
    if (!enc.waitForStarted()) return 4;
    QImage frame(width,height,QImage::Format_ARGB32_Premultiplied);
    int frames=0;
    for (;;) {
        { QPainter painter(&frame); w.render(&painter); }
        if (frame.bytesPerLine()!=width*4 ||
            enc.write(reinterpret_cast<const char*>(frame.constBits()),frame.sizeInBytes())!=frame.sizeInBytes()) return 4;
        while (enc.bytesToWrite() > frame.sizeInBytes()) if (!enc.waitForBytesWritten(30000)) return 4;
        ++frames;
        int countBefore=samples; double timeBefore=last;
        if (!QMetaObject::invokeMethod(source,"tick",Qt::BlockingQueuedConnection)) return 3;
        app.processEvents();
        if (countBefore==samples) break; // 已录最后一个时间戳，无额外静止段。
        if (!(last > timeBefore) || frames > 120*fps) return 3;
    }
    if (!frame.save(poster)) return 4;
    enc.closeWriteChannel();
    if (!enc.waitForFinished(90000) || enc.exitCode()!=0) return 4;
    std::fprintf(stderr,"已录 %d 帧，末个仿真时刻 %.9f s，%dx%d，%d fps。\n",frames,last,width,height,fps);
    return 0;
}
