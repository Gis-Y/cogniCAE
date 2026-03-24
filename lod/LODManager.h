#pragma once
#include <QObject>

// ─────────────────────────────────────────────────────────────────────────────
//  LODManager
//
//  Listens to CameraController's zoom/interaction signals and tells the
//  renderer which quality level to use:
//    FULL   — all edges visible, full vertex count
//    COARSE — edges hidden, same mesh (VTK approach: hide lines = fast enough)
//
//  In a future iteration this can swap MeshBuffer references for real
//  decimated geometry, but hiding edges is already the primary perf win.
// ─────────────────────────────────────────────────────────────────────────────
class LODManager : public QObject {
    Q_OBJECT
public:
    enum Quality { FULL = 0, COARSE };

    explicit LODManager(QObject* parent = nullptr);

    Quality CurrentQuality() const { return m_quality; }
    bool    EdgesVisible()   const { return m_quality == FULL; }

public slots:
    void OnZoomStarted()    { SetQuality(COARSE); }
    void OnZoomStopped()    { SetQuality(FULL);   }
    void OnOrbitStarted()   { SetQuality(COARSE); }
    void OnOrbitStopped()   { SetQuality(FULL);   }

signals:
    void QualityChanged(Quality q);

private:
    void SetQuality(Quality q) {
        if (m_quality == q) return;
        m_quality = q;
        emit QualityChanged(q);
    }
    Quality m_quality = FULL;
};
