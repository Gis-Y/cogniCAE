#include "ui/ValveDesignWidget.h"

#include "model/valve/ValveAssemblyBuilder.h"
#include "model/valve/ValveDrawingGenerator.h"
#include "model/valve/ValveProfileRepository.h"
#include "model/valve/ValveValidator.h"

#include <QComboBox>
#include <QDir>
#include <QFileDialog>
#include <QFormLayout>
#include <QGroupBox>
#include <QHeaderView>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QStandardPaths>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QVBoxLayout>

namespace {

constexpr int KEY_ROLE = Qt::UserRole + 1;
constexpr int TYPE_ROLE = Qt::UserRole + 2;

QTableWidgetItem* ReadOnlyItem(const QString& text)
{
    auto* item = new QTableWidgetItem(text);
    item->setFlags(item->flags() & ~Qt::ItemIsEditable);
    return item;
}

QString ToQString(const std::string& text)
{
    return QString::fromStdString(text);
}

std::string ToStdString(const QString& text)
{
    return text.trimmed().toStdString();
}

void SetField(valve::ValveSpec& spec, const std::string& key, const std::string& value)
{
    if (key == "title") spec.title = value;
    else if (key == "model") spec.model = value;
    else if (key == "standardSystem") spec.standardSystem = value;
    else if (key == "apiSpec") spec.apiSpec = value;
    else if (key == "pressureRating") spec.pressureRating = value;
    else if (key == "productSpecificationLevel") spec.productSpecificationLevel = value;
    else if (key == "performanceRequirement") spec.performanceRequirement = value;
    else if (key == "materialClass") spec.materialClass = value;
    else if (key == "temperatureClass") spec.temperatureClass = value;
    else if (key == "endConnection") spec.endConnection = value;
    else if (key == "fireSafeStandard") spec.fireSafeStandard = value;
    else if (key == "designTemperature") spec.designTemperature = value;
    else if (key == "drawingNo") spec.drawingNo = value;
    else if (key == "scale") spec.scale = value;
    else if (key == "revision") spec.revision = value;
    else if (key == "revisionDate") spec.revisionDate = value;
    else if (key == "preparedBy") spec.preparedBy = value;
    else if (key == "checkedBy") spec.checkedBy = value;
}

} // namespace

ValveDesignWidget::ValveDesignWidget(QWidget* parent)
    : QWidget(parent)
{
    m_spec = valve::ValveProfileRepository::DefaultProfile();

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(6, 6, 6, 6);
    root->setSpacing(6);

    auto* profileBox = new QGroupBox("Profile", this);
    auto* profileLayout = new QFormLayout(profileBox);
    m_profileCombo = new QComboBox(profileBox);
    profileLayout->addRow("Template", m_profileCombo);
    root->addWidget(profileBox);

    auto* paramBox = new QGroupBox("Parameters", this);
    auto* paramLayout = new QVBoxLayout(paramBox);
    m_paramTable = new QTableWidget(paramBox);
    m_paramTable->setColumnCount(4);
    m_paramTable->setHorizontalHeaderLabels({ "Parameter", "Value", "Unit", "Status" });
    m_paramTable->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
    m_paramTable->horizontalHeader()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    m_paramTable->horizontalHeader()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
    m_paramTable->horizontalHeader()->setSectionResizeMode(3, QHeaderView::ResizeToContents);
    m_paramTable->verticalHeader()->setVisible(false);
    m_paramTable->setMinimumHeight(180);
    paramLayout->addWidget(m_paramTable);
    root->addWidget(paramBox, 2);

    auto* bomBox = new QGroupBox("BOM", this);
    auto* bomLayout = new QVBoxLayout(bomBox);
    m_bomTable = new QTableWidget(bomBox);
    m_bomTable->setColumnCount(3);
    m_bomTable->setHorizontalHeaderLabels({ "Item", "Description", "Material" });
    m_bomTable->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    m_bomTable->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    m_bomTable->horizontalHeader()->setSectionResizeMode(2, QHeaderView::Stretch);
    m_bomTable->verticalHeader()->setVisible(false);
    m_bomTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
    m_bomTable->setMinimumHeight(160);
    bomLayout->addWidget(m_bomTable);
    root->addWidget(bomBox, 2);

    auto* validationBox = new QGroupBox("Validation", this);
    auto* validationLayout = new QVBoxLayout(validationBox);
    m_validationText = new QPlainTextEdit(validationBox);
    m_validationText->setReadOnly(true);
    m_validationText->setMinimumHeight(90);
    validationLayout->addWidget(m_validationText);
    root->addWidget(validationBox);

    auto* buttons = new QHBoxLayout();
    m_validateButton = new QPushButton("Validate", this);
    m_generateButton = new QPushButton("Generate 3D", this);
    m_exportStepButton = new QPushButton("Export STEP", this);
    m_exportDxfButton = new QPushButton("Export DXF", this);
    m_exportGlbButton = new QPushButton("Export GLB", this);
    buttons->addWidget(m_validateButton);
    buttons->addWidget(m_generateButton);
    buttons->addWidget(m_exportStepButton);
    buttons->addWidget(m_exportDxfButton);
    buttons->addWidget(m_exportGlbButton);
    root->addLayout(buttons);

    PopulateProfiles();
    PopulateParameterTable();
    PopulateBomTable();
    ValidateCurrentSpec(false);

    connect(m_validateButton, &QPushButton::clicked, this, &ValveDesignWidget::OnValidate);
    connect(m_generateButton, &QPushButton::clicked, this, &ValveDesignWidget::OnGenerate3d);
    connect(m_exportStepButton, &QPushButton::clicked, this, &ValveDesignWidget::OnExportStep);
    connect(m_exportDxfButton, &QPushButton::clicked, this, &ValveDesignWidget::OnExportDxf);
    connect(m_exportGlbButton, &QPushButton::clicked, this, &ValveDesignWidget::OnExportGlb);
}

void ValveDesignWidget::PopulateProfiles()
{
    m_profileCombo->clear();
    for (const auto& id : valve::ValveProfileRepository::AvailableProfileIds()) {
        m_profileCombo->addItem(ToQString(id));
    }
}

void ValveDesignWidget::PopulateParameterTable()
{
    struct FieldRow { std::string key; std::string label; std::string value; };
    const std::vector<FieldRow> fields = {
        { "title", "Title", m_spec.title },
        { "model", "Model", m_spec.model },
        { "standardSystem", "Standard system", m_spec.standardSystem },
        { "apiSpec", "API specification", m_spec.apiSpec },
        { "pressureRating", "Pressure rating", m_spec.pressureRating },
        { "productSpecificationLevel", "Product specification level", m_spec.productSpecificationLevel },
        { "performanceRequirement", "Performance requirement", m_spec.performanceRequirement },
        { "materialClass", "Material class", m_spec.materialClass },
        { "temperatureClass", "Temperature class", m_spec.temperatureClass },
        { "endConnection", "End connection", m_spec.endConnection },
        { "fireSafeStandard", "Fire-safe standard", m_spec.fireSafeStandard },
        { "designTemperature", "Design temperature", m_spec.designTemperature },
        { "drawingNo", "Drawing no.", m_spec.drawingNo },
        { "scale", "Scale", m_spec.scale },
        { "revision", "Revision", m_spec.revision },
        { "revisionDate", "Revision date", m_spec.revisionDate },
        { "preparedBy", "Prepared by", m_spec.preparedBy },
        { "checkedBy", "Checked by", m_spec.checkedBy }
    };

    m_paramTable->setRowCount(static_cast<int>(fields.size() + m_spec.dimensions.size()));

    int row = 0;
    for (const auto& field : fields) {
        auto* name = ReadOnlyItem(ToQString(field.label));
        name->setData(KEY_ROLE, ToQString(field.key));
        name->setData(TYPE_ROLE, "field");
        m_paramTable->setItem(row, 0, name);
        m_paramTable->setItem(row, 1, new QTableWidgetItem(ToQString(field.value)));
        m_paramTable->setItem(row, 2, ReadOnlyItem(""));
        m_paramTable->setItem(row, 3, ReadOnlyItem("locked"));
        ++row;
    }

    for (const auto& dim : m_spec.dimensions) {
        auto* name = ReadOnlyItem(ToQString(dim.label));
        name->setData(KEY_ROLE, ToQString(dim.key));
        name->setData(TYPE_ROLE, "dimension");
        m_paramTable->setItem(row, 0, name);
        m_paramTable->setItem(row, 1, new QTableWidgetItem(QString::number(dim.value, 'f', 3)));
        m_paramTable->setItem(row, 2, ReadOnlyItem(ToQString(dim.unit)));
        m_paramTable->setItem(row, 3, ReadOnlyItem(dim.requiresConfirmation ? "confirm" : "locked"));
        ++row;
    }
}

void ValveDesignWidget::PopulateBomTable()
{
    m_bomTable->setRowCount(static_cast<int>(m_spec.bom.size()));
    for (int row = 0; row < static_cast<int>(m_spec.bom.size()); ++row) {
        const auto& item = m_spec.bom[static_cast<size_t>(row)];
        m_bomTable->setItem(row, 0, ReadOnlyItem(ToQString(item.itemNo)));
        m_bomTable->setItem(row, 1, ReadOnlyItem(ToQString(item.description)));
        m_bomTable->setItem(row, 2, ReadOnlyItem(ToQString(item.material)));
    }
}

void ValveDesignWidget::ApplyUiToSpec()
{
    for (int row = 0; row < m_paramTable->rowCount(); ++row) {
        QTableWidgetItem* keyItem = m_paramTable->item(row, 0);
        QTableWidgetItem* valueItem = m_paramTable->item(row, 1);
        if (!keyItem || !valueItem) continue;

        const std::string key = ToStdString(keyItem->data(KEY_ROLE).toString());
        const QString type = keyItem->data(TYPE_ROLE).toString();
        if (type == "field") {
            SetField(m_spec, key, ToStdString(valueItem->text()));
        }
        else if (type == "dimension") {
            bool ok = false;
            const double value = valueItem->text().toDouble(&ok);
            if (ok) {
                m_spec.SetDimensionValue(key, value);
            }
        }
    }
}

bool ValveDesignWidget::ValidateCurrentSpec(bool showMessageBox)
{
    ApplyUiToSpec();
    const valve::ValveValidationResult result = valve::ValveValidator::Validate(m_spec);
    m_validationText->setPlainText(ToQString(result.Summary()));

    if (showMessageBox) {
        QMessageBox::information(this, "Valve validation",
            result.IsOk() ? "Validation passed." : "Validation has errors. See the validation panel.");
    }
    return result.IsOk();
}

bool ValveDesignWidget::BuildStepToPath(const QString& path, QString* errorMessage)
{
    if (!ValidateCurrentSpec(false)) {
        if (errorMessage) *errorMessage = "Validation failed.";
        return false;
    }

    valve::ValveAssemblyResult result = valve::ValveAssemblyBuilder::Build(m_spec);
    if (!result.IsValid()) {
        if (errorMessage) *errorMessage = "Failed to build valve assembly.";
        return false;
    }

    std::string stepError;
    if (!valve::ValveAssemblyBuilder::WriteStep(result.document,
        path.toLocal8Bit().constData(), &stepError)) {
        if (errorMessage) *errorMessage = ToQString(stepError);
        return false;
    }

    if (!result.warnings.empty()) {
        QString text = m_validationText->toPlainText();
        text += "\nBuild warnings:\n";
        for (const auto& warning : result.warnings) {
            text += "- " + ToQString(warning) + "\n";
        }
        m_validationText->setPlainText(text);
    }

    m_lastStepPath = path;
    return true;
}

bool ValveDesignWidget::BuildGlbToPath(const QString& path, QString* errorMessage)
{
    if (!ValidateCurrentSpec(false)) {
        if (errorMessage) *errorMessage = "Validation failed.";
        return false;
    }

    valve::ValveAssemblyResult result = valve::ValveAssemblyBuilder::Build(m_spec);
    if (!result.IsValid()) {
        if (errorMessage) *errorMessage = "Failed to build valve assembly.";
        return false;
    }

    std::string glbError;
    if (!valve::ValveAssemblyBuilder::WriteGlb(result.document,
        path.toLocal8Bit().constData(), &glbError)) {
        if (errorMessage) *errorMessage = ToQString(glbError);
        return false;
    }

    if (!result.warnings.empty()) {
        QString text = m_validationText->toPlainText();
        text += "\nBuild warnings:\n";
        for (const auto& warning : result.warnings) {
            text += "- " + ToQString(warning) + "\n";
        }
        m_validationText->setPlainText(text);
    }

    return true;
}

QString ValveDesignWidget::DefaultTempStepPath() const
{
    QDir dir(QStandardPaths::writableLocation(QStandardPaths::TempLocation));
    dir.mkpath("CogniCAEValve");
    return dir.filePath("CogniCAEValve/valve_cover_od90_demo.step");
}

void ValveDesignWidget::OnValidate()
{
    ValidateCurrentSpec(true);
}

void ValveDesignWidget::OnGenerate3d()
{
    QString error;
    const QString path = DefaultTempStepPath();
    if (!BuildStepToPath(path, &error)) {
        QMessageBox::critical(this, "Generate 3D", error);
        return;
    }
    emit StepGenerated(path);
}

void ValveDesignWidget::OnExportStep()
{
    const QString path = QFileDialog::getSaveFileName(
        this,
        "Export valve STEP",
        QDir::home().filePath("valve_cover_od90_demo.step"),
        "STEP Files (*.step *.stp)");
    if (path.isEmpty()) return;

    QString error;
    if (!BuildStepToPath(path, &error)) {
        QMessageBox::critical(this, "Export STEP", error);
        return;
    }
    emit StepGenerated(path);
}

void ValveDesignWidget::OnExportDxf()
{
    if (!ValidateCurrentSpec(false)) {
        QMessageBox::critical(this, "Export DXF", "Validation failed.");
        return;
    }

    const QString path = QFileDialog::getSaveFileName(
        this,
        "Export valve cover DXF",
        QDir::home().filePath("valve_cover_od90_demo.dxf"),
        "DXF Files (*.dxf)");
    if (path.isEmpty()) return;

    std::string error;
    if (!valve::ValveDrawingGenerator::WriteDxf(m_spec,
        path.toLocal8Bit().constData(), &error)) {
        QMessageBox::critical(this, "Export DXF", ToQString(error));
        return;
    }
    emit DxfGenerated(path);
}

void ValveDesignWidget::OnExportGlb()
{
    const QString path = QFileDialog::getSaveFileName(
        this,
        "Export valve cover GLB",
        QDir::home().filePath("valve_cover_od90_demo.glb"),
        "GLB Files (*.glb)");
    if (path.isEmpty()) return;

    QString error;
    if (!BuildGlbToPath(path, &error)) {
        QMessageBox::critical(this, "Export GLB", error);
        return;
    }

    QMessageBox::information(this, "Export GLB", "GLB exported:\n" + path);
}
