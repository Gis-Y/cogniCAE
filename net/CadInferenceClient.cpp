#include "CadInferenceClient.h"

#include <QFile>
#include <QFileInfo>
#include <QHttpMultiPart>
#include <QHttpPart>
#include <QJsonDocument>
#include <QJsonObject>
#include <QNetworkRequest>
#include <QNetworkProxy>
#include <QUrl>

// ── 构造 / 析构 ───────────────────────────────────────────────────────────────
CadInferenceClient::CadInferenceClient(const QString& serverUrl, QObject* parent)
    : QObject(parent)
    , m_serverUrl(serverUrl.endsWith('/') ? serverUrl.chopped(1) : serverUrl)
    , m_nam(new QNetworkAccessManager(this))
{
    // 用系统代理（校园网需要），不强制 NoProxy
}

CadInferenceClient::~CadInferenceClient() { cancel(); }

// ── 公共接口 ──────────────────────────────────────────────────────────────────
void CadInferenceClient::predict(const QString& imagePath)
{
    cancel();
    m_imagePath = imagePath;

    QFile* file = new QFile(imagePath, this);
    if (!file->open(QIODevice::ReadOnly)) {
        emit errorOccurred(m_taskId, QString("无法打开图片: %1").arg(imagePath));
        file->deleteLater();
        return;
    }

    emit statusChanged("uploading");

    QHttpMultiPart* multiPart = new QHttpMultiPart(QHttpMultiPart::FormDataType, this);
    QHttpPart imagePart;
    imagePart.setHeader(QNetworkRequest::ContentDispositionHeader,
        QString("form-data; name=\"file\"; filename=\"%1\"")
        .arg(QFileInfo(imagePath).fileName()));
    imagePart.setHeader(QNetworkRequest::ContentTypeHeader, "image/png");
    imagePart.setBodyDevice(file);
    file->setParent(multiPart);
    multiPart->append(imagePart);

    QNetworkRequest req(QUrl(m_serverUrl + "/predict"));
    m_uploadReply = m_nam->post(req, multiPart);
    multiPart->setParent(m_uploadReply);

    connect(m_uploadReply, &QNetworkReply::finished,
        this, &CadInferenceClient::onUploadFinished);
}

void CadInferenceClient::cancel()
{
    if (m_pollTimer) { m_pollTimer->stop(); m_pollTimer->deleteLater(); m_pollTimer = nullptr; }
    if (m_uploadReply) { m_uploadReply->abort();   m_uploadReply->deleteLater();   m_uploadReply = nullptr; }
    if (m_pollReply) { m_pollReply->abort();     m_pollReply->deleteLater();     m_pollReply = nullptr; }
    if (m_downloadReply) { m_downloadReply->abort(); m_downloadReply->deleteLater(); m_downloadReply = nullptr; }
    m_taskId.clear();
}

// ── 第一步：上传完成，拿到 task_id ───────────────────────────────────────────
void CadInferenceClient::onUploadFinished()
{
    if (m_uploadReply->error() != QNetworkReply::NoError) {
        emit errorOccurred(m_taskId,
            QString("上传失败: %1").arg(m_uploadReply->errorString()));
        cleanup(); return;
    }

    QByteArray body = m_uploadReply->readAll();
    m_uploadReply->deleteLater();
    m_uploadReply = nullptr;

    QJsonDocument doc = QJsonDocument::fromJson(body);
    if (doc.isNull() || !doc.object().contains("task_id")) {
        emit errorOccurred(m_taskId, QString("响应格式错误: %1").arg(QString(body)));
        return;
    }

    m_taskId = doc.object()["task_id"].toString();
    emit statusChanged("queued");

    // ── 第二步：启动 HTTP 轮询（替代 WebSocket）──────────────────
    startPolling();
}

// ── 第二步：HTTP 轮询 ─────────────────────────────────────────────────────────
void CadInferenceClient::startPolling()
{
    m_pollTimer = new QTimer(this);
    m_pollTimer->setInterval(2000);   // 每 2 秒查询一次，可按需调整
    connect(m_pollTimer, &QTimer::timeout, this, &CadInferenceClient::onPollTimer);
    m_pollTimer->start();

    emit statusChanged("running");
}

void CadInferenceClient::onPollTimer()
{
    // 上一次轮询还没回来，跳过本次
    if (m_pollReply) return;

    QNetworkRequest req(QUrl(m_serverUrl + "/status/" + m_taskId));
    m_pollReply = m_nam->get(req);

    connect(m_pollReply, &QNetworkReply::finished,
        this, &CadInferenceClient::onPollFinished);
}

void CadInferenceClient::onPollFinished()
{
    if (m_pollReply->error() != QNetworkReply::NoError) {
        // 网络抖动，本次忽略，等下次 timer 重试
        m_pollReply->deleteLater();
        m_pollReply = nullptr;
        return;
    }

    QByteArray body = m_pollReply->readAll();
    m_pollReply->deleteLater();
    m_pollReply = nullptr;

    QJsonDocument doc = QJsonDocument::fromJson(body);
    if (doc.isNull()) return;

    QString status = doc.object()["status"].toString();

    if (status == "done") {
        m_pollTimer->stop();
        m_pollTimer->deleteLater();
        m_pollTimer = nullptr;

        emit statusChanged("downloading");
        downloadStep();

    }
    else if (status == "failed") {
        m_pollTimer->stop();
        QString err = doc.object()["error"].toString("推理失败");
        emit statusChanged("failed");
        emit errorOccurred(m_taskId, err);
        cleanup();
    }
    // "queued" / "running" → 什么都不做，等下一次 timer
}

// ── 第三步：下载 STEP（与原来一致）──────────────────────────────────────────
void CadInferenceClient::downloadStep()
{
    QNetworkRequest req(QUrl(m_serverUrl + "/download/" + m_taskId));
    m_downloadReply = m_nam->get(req);

    connect(m_downloadReply, &QNetworkReply::finished,
        this, &CadInferenceClient::onDownloadFinished);
}

void CadInferenceClient::onDownloadFinished()
{
    if (m_downloadReply->error() != QNetworkReply::NoError) {
        emit errorOccurred(m_taskId,
            QString("下载失败: %1").arg(m_downloadReply->errorString()));
        cleanup(); return;
    }

    QByteArray stepData = m_downloadReply->readAll();
    QString taskId = m_taskId;

    m_downloadReply->deleteLater();
    m_downloadReply = nullptr;

    emit statusChanged("done");
    emit stepReady(taskId, stepData);
    cleanup();
}

// ── 清理 ─────────────────────────────────────────────────────────────────────
void CadInferenceClient::cleanup()
{
    if (m_pollTimer) { m_pollTimer->stop(); m_pollTimer->deleteLater();       m_pollTimer = nullptr; }
    if (m_uploadReply) { m_uploadReply->deleteLater();                          m_uploadReply = nullptr; }
    if (m_pollReply) { m_pollReply->deleteLater();                            m_pollReply = nullptr; }
    if (m_downloadReply) { m_downloadReply->deleteLater();                        m_downloadReply = nullptr; }
}