#include <QApplication>
#include <QSurfaceFormat>
#include "app/CogniCAE.h"
#ifdef _DEBUG
#define _CRTDBG_MAP_ALLOC
#include <crtdbg.h>
#endif

int main(int argc, char* argv[])
{
#ifdef _DEBUG
    _CrtSetDbgFlag(_CRTDBG_ALLOC_MEM_DF | _CRTDBG_LEAK_CHECK_DF);

    // 让程序在第 8103 次内存分配时中断
    //_CrtSetBreakAlloc(8103);
#endif

    int ret = 0;

    {
        QCoreApplication::setAttribute(Qt::AA_UseDesktopOpenGL);
        QApplication::setAttribute(Qt::AA_UseHighDpiPixmaps);

        QApplication app(argc, argv);

        QSurfaceFormat fmt;
        fmt.setVersion(3, 3);
        fmt.setProfile(QSurfaceFormat::CoreProfile);
        fmt.setDepthBufferSize(32);
        fmt.setStencilBufferSize(8);
        fmt.setSwapBehavior(QSurfaceFormat::DoubleBuffer);
        fmt.setSwapInterval(1);
        QSurfaceFormat::setDefaultFormat(fmt);

        CogniCAE window;
        window.show();

        ret = app.exec();
    }

    return ret;
}
