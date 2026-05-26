#include <QApplication>
#include <QSurfaceFormat>
#include "app/CogniCAE.h"

int main(int argc, char* argv[])
{
    QCoreApplication::setAttribute(Qt::AA_UseDesktopOpenGL);
    // High-DPI support
    QApplication::setAttribute(Qt::AA_UseHighDpiPixmaps);

    QApplication app(argc, argv);
    app.setApplicationName("CogniCAE");
    app.setOrganizationName("CogniCAE");

    // ── Request OpenGL 3.3 Core globally ─────────────────────────────────────
    // Must be set BEFORE any QOpenGLWidget is constructed.
    QSurfaceFormat fmt;
    fmt.setVersion(3, 3);
    fmt.setProfile(QSurfaceFormat::CoreProfile);
    fmt.setDepthBufferSize(32);
    fmt.setStencilBufferSize(8);
    fmt.setSwapBehavior(QSurfaceFormat::DoubleBuffer);
    fmt.setSwapInterval(1);   // vsync on
    QSurfaceFormat::setDefaultFormat(fmt);

    CogniCAE window;
    window.show();

    return app.exec();
}
