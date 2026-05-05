#pragma once
#include <QDialog>

class DxfCanvas;

// ─────────────────────────────────────────────────────────────────────────────
// DxfViewerDialog
//   独立对话框：包含工具栏（打开文件、适应窗口）+ DxfCanvas 画布
//   用法：
//       auto* dlg = new DxfViewerDialog(this);
//       dlg->show();          // 非模态，让用户继续操作主窗口
// ─────────────────────────────────────────────────────────────────────────────
class DxfViewerDialog : public QDialog {
    Q_OBJECT
public:
    explicit DxfViewerDialog(QWidget* parent = nullptr);

private slots:
    void OnOpenDxf();
    void OnFitAll();

private:
    void LoadDxf(const QString& path);
    void LoadDxfIntoCanvas(const QString& path);

    DxfCanvas* m_canvas = nullptr;
};
