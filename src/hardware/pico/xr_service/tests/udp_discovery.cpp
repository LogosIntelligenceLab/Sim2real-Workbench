#include <QCoreApplication>
#include <QElapsedTimer>
#include <QNetworkDatagram>
#include <QScopeGuard>
#include <QSemaphore>
#include <QTcpSocket>
#include <QUdpSocket>
#include <iostream>

#include "Manage/TCPConnectionManage/tcpconnectionmanage.h"
#include "Manage/TCPConnectionManage/tcpserverworker.h"

using namespace DevConnSDK;

// Use the production event loops with ephemeral ports and a stalled interface lookup.
class LoopbackWorker final : public TcpServerWorker {
public:
    explicit LoopbackWorker(quint16 port) : udpPort(port) {}
    QSemaphore scanning, resume;

private:
    const quint16 udpPort;
    void run() override {
        serve(QHostAddress::LocalHost, 0, udpPort, [this] {
            scanning.release();
            resume.acquire();
            resume.release();  // Keep the gate open for subsequent timer ticks.
            return QStringList{"127.0.0.1"};
        });
    }
};

static QByteArray frame(int command, const QString& payload) {
    TcpMessage message(command, payload);
    message.m_head.head = TCP_CLIENT_MSG_HEAD_CODE;
    return message.toByteArray();
}

#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "Failed: " #condition << " at " << __LINE__ << '\n'; return 1; } } while (false)

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    QUdpSocket listener;
    CHECK(listener.bind(QHostAddress("127.0.0.255"), 0));
    TcpConnectionManage manager;
    ConnectEventHandlerInQt handler;
    manager.setConnectEventHandlerInQt(&handler);
    QSemaphore received;
    QObject::connect(&handler, &ConnectEventHandlerInQt::userBinaryMsgSignal,
        [&](QString id, int, QByteArray data) {
            if (id == "TestDevice" && data.size() > 1 && data[1] == char(0x6d))
                received.release();
        });

    LoopbackWorker worker(listener.localPort());
    worker.m_managerHandler = &manager;
    worker.moveToThread(&worker);
    worker.start();
    auto cleanup = qScopeGuard([&] {
        worker.quit();
        worker.resume.release();
        worker.wait();
    });
    quint16 port = 0;
    QMetaObject::invokeMethod(&worker, [&] { port = worker.m_tcpServer->serverPort(); },
                              Qt::BlockingQueuedConnection);
    CHECK(port != 0);
    QTcpSocket client;
    client.connectToHost(QHostAddress::LocalHost, port);
    CHECK(client.waitForConnected(1000));
    const auto body = frame(0x6d, "{\"test\":1}");
    client.write(frame(TCP_CLIENT_MSG_CONNECT, "TestDevice|0") + body);
    client.flush();
    CHECK(received.tryAcquire(1, 1000));

    CHECK(worker.scanning.tryAcquire(1, 2000));
    QElapsedTimer elapsed;
    elapsed.start();
    for (int i = 0; i < 320; ++i) {
        CHECK(client.write(body) == body.size());
        client.flush();
        // Every frame must arrive before enumeration is allowed to return.
        CHECK(received.tryAcquire(1, 250));
        QThread::msleep(11);
    }
    std::cout << "320 frames received during " << elapsed.elapsed() << " ms discovery stall\n";
    worker.resume.release();
    CHECK(listener.waitForReadyRead(1500));
    const auto packet = listener.receiveDatagram().data();
    CHECK(packet.size() == sizeof(TCPMsgHead) + 9 + sizeof(TCPMsgTail));
    CHECK(packet.startsWith(QByteArray::fromHex("cf7e09000000") + "127.0.0.1"));
    CHECK(packet.back() == char(TCP_CLIENT_MSG_TAIL_CODE));
    // The timer must run again after the stall.
    CHECK(worker.scanning.tryAcquire(1, 1500));
    return 0;
}
