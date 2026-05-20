#include "app/AppState.h"
#include "util/ScopeExit.h"
#include <QDebug>
#include <QElapsedTimer>
#include <QString>

bool AppState::ImportStep(const std::string& filepath) {
    const QString qpath = QString::fromStdString(filepath);
    QElapsedTimer totalTimer;
    totalTimer.start();
    auto totalLog = util::MakeScopeExit([&] {
        qInfo().noquote()
            << QString("[ImportTiming] AppState::ImportStep total: %1 ms file=%2 faces=%3 edges=%4")
            .arg(totalTimer.elapsed())
            .arg(qpath)
            .arg(m_meshDB.FaceCount())
            .arg(m_meshDB.EdgeCount());
        });

    {
        QElapsedTimer timer;
        timer.start();
        auto log = util::MakeScopeExit([&] {
            qInfo().noquote()
                << QString("[ImportTiming] Clear: %1 ms").arg(timer.elapsed());
            });
        Clear();
    }

    {
        QElapsedTimer timer;
        timer.start();
        auto log = util::MakeScopeExit([&] {
            qInfo().noquote()
                << QString("[ImportTiming] ModelIO::Read: %1 ms").arg(timer.elapsed());
            });
        if (!m_modelIO.Read(filepath, GeomSTP)) {
            qWarning() << "[AppState] ModelIO::Read failed for" << qpath;
            return false;
        }
    }

    {
        QElapsedTimer timer;
        timer.start();
        auto log = util::MakeScopeExit([&] {
            qInfo().noquote()
                << QString("[ImportTiming] ModelIO::Perform: %1 ms").arg(timer.elapsed());
            });
        m_modelIO.Perform();
    }

    {
        QElapsedTimer timer;
        timer.start();
        auto log = util::MakeScopeExit([&] {
            qInfo().noquote()
                << QString("[ImportTiming] MeshDB::Populate: %1 ms").arg(timer.elapsed());
            });
        m_meshDB.Populate(m_modelIO);
    }

    {
        QElapsedTimer timer;
        timer.start();
        auto log = util::MakeScopeExit([&] {
            qInfo().noquote()
                << QString("[ImportTiming] SceneGraph::PopulateFromModelTree: %1 ms").arg(timer.elapsed());
            });
        m_sceneGraph.Populate(m_modelIO, m_meshDB);
    }

    {
        QElapsedTimer timer;
        timer.start();
        auto log = util::MakeScopeExit([&] {
            qInfo().noquote()
                << QString("[ImportTiming] ApplyFallbackColorsByGroups: %1 ms").arg(timer.elapsed());
            });
        m_meshDB.ApplyFallbackColorsByGroups(m_sceneGraph.FaceGroups());
    }

    qDebug() << "[AppState] Imported" << m_meshDB.FaceCount()
        << "faces from" << qpath;
    return !m_meshDB.IsEmpty();
}

void AppState::Clear() {
    m_meshDB.Clear();
    m_sceneGraph.Clear();
}
