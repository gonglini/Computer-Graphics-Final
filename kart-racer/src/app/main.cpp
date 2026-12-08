#include <QApplication>
#include <QCommandLineParser>
#include <QFont>
#include <QPalette>
#include <QStyleFactory>
#include <QSurfaceFormat>
#include <QVTKOpenGLNativeWidget.h>

#include "KartWindow.h"

// Optional scripted demo (screenshots):
//   KartRacer.exe --auto --shot 8:a.png --shot 12:b_ui.png --quit 13
static void applyTheme(QApplication& app)
{
    app.setStyle(QStyleFactory::create("Fusion"));
    QFont f(QStringLiteral("Malgun Gothic"), 9);
    app.setFont(f);
    QPalette p;
    const QColor bg(0x12, 0x15, 0x1c), base(0x0d, 0x10, 0x16), panel(0x18, 0x1c, 0x25), text(0xe6, 0xea, 0xf2);
    p.setColor(QPalette::Window, bg);
    p.setColor(QPalette::WindowText, text);
    p.setColor(QPalette::Base, base);
    p.setColor(QPalette::AlternateBase, panel);
    p.setColor(QPalette::Text, text);
    p.setColor(QPalette::Button, panel);
    p.setColor(QPalette::ButtonText, text);
    p.setColor(QPalette::Highlight, QColor(0xf5, 0x9e, 0x0b));
    p.setColor(QPalette::HighlightedText, Qt::black);
    app.setPalette(p);
    app.setStyleSheet(QStringLiteral(R"(
QToolBar { background: #12151c; border: none; border-bottom: 1px solid #1f2532; padding: 4px 6px; spacing: 4px; }
QToolButton { color: #d5dbe6; background: transparent; border: 1px solid transparent; border-radius: 7px; padding: 4px 9px; }
QToolButton:hover { background: #1f2735; border-color: #2c3647; }
QToolButton:checked { background: rgba(245,158,11,0.22); border-color: #f59e0b; color: #ffffff; }
QLabel { color: #aeb7c6; }
QComboBox { background: #1a1f29; color: #e6eaf2; border: 1px solid #2a3140; border-radius: 7px; padding: 3px 8px; }
QDockWidget::title { background: #161a22; padding: 7px 10px; border-bottom: 1px solid #222a38; }
QTreeWidget, QTextBrowser { background: #0f1218; color: #d8dee9; border: none; }
QTreeView::item:selected { background: #3a2a10; color: #ffffff; }
QStatusBar { background: #0b0e13; color: #8f9aab; border-top: 1px solid #1f2532; }
)"));
}

int main(int argc, char* argv[])
{
    QSurfaceFormat::setDefaultFormat(QVTKOpenGLNativeWidget::defaultFormat());
    QApplication app(argc, argv);
    applyTheme(app);

    QCommandLineParser parser;
    parser.addHelpOption();
    parser.addOption({ "auto", "The player's kart drives itself (demo)." });
    parser.addOption({ "camera", "0 chase, 1 cockpit, 2 top.", "mode", "0" });
    parser.addOption({ "ai", "Number of AI karts 0..3.", "n", "3" });
    parser.addOption({ "shot", "Screenshot seconds:path.png (repeatable; *_ui.png = whole window).", "spec" });
    parser.addOption({ "quit", "Quit after N seconds.", "sec" });
    parser.process(app);

    DemoOptions demo;
    demo.autoDrive = parser.isSet("auto");
    demo.camera = parser.value("camera").toInt();
    demo.ai = parser.value("ai").toInt();
    for (const QString& s : parser.values("shot"))
    {
        const int c = s.indexOf(':');
        if (c > 0)
            demo.shots.push_back({ s.left(c).toDouble(), s.mid(c + 1) });
    }
    if (parser.isSet("quit"))
        demo.quitAt = parser.value("quit").toDouble();
    demo.enabled = !demo.shots.empty() || demo.quitAt > 0.0;

    auto* w = new KartWindow(demo);
    w->show();
    const int rc = app.exec();
    delete w;
    return rc;
}
