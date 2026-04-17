#pragma once

#include <QObject>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QTimer>          // ← 替换 QWebSocket
#include <QString>
#include <QByteArray>

class CadInferenceClient : public QObject
{
    Q_OBJECT

public:
    explicit CadInferenceClient(const QString& serverUrl, QObject* parent = nullptr);
    ~CadInferenceClient();

    void predict(const QString& imagePath);
    void cancel();
    QString currentTaskId() const { return m_taskId; }

signals:
    void stepReady(const QString& taskId, const QByteArray& stepData);
    void errorOccurred(const QString& taskId, const QString& errorMsg);
    void statusChanged(const QString& status);

private slots:
    void onUploadFinished();
    void onPollTimer();           // ← 替换 WebSocket 的三个槽
    void onPollFinished();
    void onDownloadFinished();

private:
    void startPolling();
    void downloadStep();
    void cleanup();

    QString                m_serverUrl;
    QString                m_taskId;
    QString                m_imagePath;

    QNetworkAccessManager* m_nam;
    QNetworkReply* m_uploadReply = nullptr;
    QNetworkReply* m_pollReply = nullptr;   // ← 新增
    QNetworkReply* m_downloadReply = nullptr;
    QTimer* m_pollTimer = nullptr;   // ← 新增（替换 QWebSocket）
};