#pragma once

#include "model/valve/ValveSpec.h"

#include <QWidget>

class QComboBox;
class QPlainTextEdit;
class QPushButton;
class QTableWidget;

class ValveDesignWidget : public QWidget {
    Q_OBJECT
public:
    explicit ValveDesignWidget(QWidget* parent = nullptr);

signals:
    void StepGenerated(const QString& path);
    void DxfGenerated(const QString& path);

private slots:
    void OnValidate();
    void OnGenerate3d();
    void OnExportStep();
    void OnExportDxf();
    void OnExportGlb();

private:
    void PopulateProfiles();
    void PopulateParameterTable();
    void PopulateBomTable();
    void ApplyUiToSpec();
    bool ValidateCurrentSpec(bool showMessageBox);
    bool BuildStepToPath(const QString& path, QString* errorMessage);
    bool BuildGlbToPath(const QString& path, QString* errorMessage);
    QString DefaultTempStepPath() const;

    valve::ValveSpec m_spec;
    QString m_lastStepPath;

    QComboBox* m_profileCombo = nullptr;
    QTableWidget* m_paramTable = nullptr;
    QTableWidget* m_bomTable = nullptr;
    QPlainTextEdit* m_validationText = nullptr;
    QPushButton* m_validateButton = nullptr;
    QPushButton* m_generateButton = nullptr;
    QPushButton* m_exportStepButton = nullptr;
    QPushButton* m_exportDxfButton = nullptr;
    QPushButton* m_exportGlbButton = nullptr;
};
