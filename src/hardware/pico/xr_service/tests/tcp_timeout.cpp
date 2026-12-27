#include <QCoreApplication>
#include <QDateTime>
#include <QElapsedTimer>
#include <QThread>
#include <QTcpServer>
#include <QTcpSocket>
#include <iostream>
#include "EventHandler/connecteventhandlerinqt.h"
#include "Manage/TCPConnectionManage/tcpconnectionmanage.h"
#include "Manage/TCPConnectionManage/tcpserverworker.h"

using namespace DevConnSDK;
static void pump() {
    QElapsedTimer timer;
    timer.start();
    while (timer.elapsed() < 80) {
        QCoreApplication::processEvents();
        QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        QThread::msleep(1);
    }
}
static void send(QTcpSocket& socket, int command, QByteArray payload) {
    TcpMessage message;
    message.m_head.head = TCP_CLIENT_MSG_HEAD_CODE;
    message.m_head.cmd = command;
    message.m_head.length = payload.size();
    message.m_msg = payload;
    message.m_tail.timeStamp = 0;
    message.m_tail.tail = TCP_CLIENT_MSG_TAIL_CODE;
    socket.write(message.toByteArray());
    socket.flush();
    pump();
}
#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "Failed: " #condition << " at " << __LINE__ << '\n'; return 1; } } while (false)
int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    TcpConnectionManage manager;
    ConnectEventHandlerInQt handler;
    manager.setConnectEventHandlerInQt(&handler);
    TcpServerWorker worker;
    QTcpServer server;
    worker.m_tcpServer = &server;
    worker.m_managerHandler = &manager;
    QObject::connect(&server, &QTcpServer::newConnection, &worker, &TcpServerWorker::onNewTcpConnection);
    int received = 0;
    QObject::connect(&handler, &ConnectEventHandlerInQt::userBinaryMsgSignal,
        [&](QString, int, QByteArray data) { if (data.size() > 1 && data[1] == char(0x6d)) ++received; });
    CHECK(server.listen(QHostAddress::LocalHost, 0));
    QTcpSocket first;
    first.connectToHost(QHostAddress::LocalHost, server.serverPort());
    CHECK(first.waitForConnected(1000));
    pump();
    send(first, 0x19, "TestDevice|0");
    send(first, 0x23, "");
    send(first, 0x6d, "{\"frame\":1}");
    CHECK(received == 1);
    worker.onCheckConnection();
    CHECK(worker.m_connectDevice.size() == 1); // Fresh heartbeat remains connected.
    // Inject elapsed time; no 20-second sleep or robot endpoint is needed.
    worker.m_connectDevice["TestDevice"].m_currentHeartBeatTime = QDateTime::currentSecsSinceEpoch() - 21;
    worker.onCheckConnection();
    pump();
    CHECK(worker.m_connectDevice.isEmpty());
    CHECK(first.state() == QAbstractSocket::UnconnectedState); // Original bug fails here.
    CHECK(worker.m_tempTcpMap.isEmpty());

    QTcpSocket second;
    second.connectToHost(QHostAddress::LocalHost, server.serverPort());
    CHECK(second.waitForConnected(1000));
    pump();
    send(second, 0x19, "TestDevice|0");
    send(second, 0x23, "");
    send(second, 0x6d, "{\"frame\":2}");
    CHECK(received == 2);
    CHECK(worker.m_connectDevice.size() == 1);

    // Replacement of a still-open connection must close its old socket too.
    worker.m_connectDevice["TestDevice"].m_currentHeartBeatTime = QDateTime::currentSecsSinceEpoch() - 21;
    QTcpSocket third;
    third.connectToHost(QHostAddress::LocalHost, server.serverPort());
    CHECK(third.waitForConnected(1000));
    pump();
    send(third, 0x19, "TestDevice|0");
    CHECK(second.state() == QAbstractSocket::UnconnectedState);
    worker.onCheckConnection(); // Old connection's expired timestamp must not survive.
    CHECK(worker.m_connectDevice.size() == 1);
    send(third, 0x6d, "{\"frame\":3}");
    CHECK(received == 3);
    CHECK(worker.m_tempTcpMap.isEmpty());
    worker.m_tcpServer = nullptr;
    std::cout << "Heartbeat timeout closes the socket; reconnect and replacement deliver frames.\n";
}
