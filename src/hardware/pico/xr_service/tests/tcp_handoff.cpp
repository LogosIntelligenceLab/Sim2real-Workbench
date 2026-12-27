#include <QCoreApplication>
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
    while (timer.elapsed() < 50) {
        QCoreApplication::processEvents();
        QThread::msleep(1);
    }
}

static QByteArray frame(int command, const QByteArray& payload) {
    TcpMessage message;
    message.m_head.head = 0x3f;
    message.m_head.cmd = command;
    message.m_head.length = payload.size();
    message.m_msg = payload;
    message.m_tail.timeStamp = 123;
    message.m_tail.tail = 0xa5;
    return message.toByteArray();
}

// Real loopback sockets exercise Qt readyRead and the device promotion callback.
// No headset, ROS publisher, or robot control endpoint is used.
static bool check(int split, bool complete_before_partial, bool fragmented_hello) {
    TcpConnectionManage manager;
    ConnectEventHandlerInQt handler;
    manager.setConnectEventHandlerInQt(&handler);
    TcpServerWorker worker;
    QTcpServer server;
    worker.m_tcpServer = &server;
    worker.m_managerHandler = &manager;
    QObject::connect(&server, &QTcpServer::newConnection,
                     &worker, &TcpServerWorker::onNewTcpConnection);
    const auto body = frame(0x6d, "{\"test\":1}");
    const auto hello = frame(0x19, "TestDevice|0");
    int received = 0, tapped = 0;
    bool intact = true;
    QObject::connect(&handler, &ConnectEventHandlerInQt::packetReceived,
                     [&](QString uid, int cmd, QByteArray data) {
        if (cmd == 0x6d) {
            ++tapped;
            intact &= uid == "TestDevice" && data == "{\"test\":1}";
        }
    });
    QObject::connect(&handler, &ConnectEventHandlerInQt::userBinaryMsgSignal,
                     [&](QString uid, int, QByteArray data) {
        if (data.size() > 1 && data[1] == char(0x6d)) {
            ++received;
            // The vendor serializer changes only the direction byte.
            data[0] = char(0x3f);
            intact &= uid == "TestDevice" && data == body;
        }
    });
    if (!server.listen(QHostAddress::LocalHost, 0)) return false;
    for (int connection = 0; connection < 2; ++connection) {
        QTcpSocket client;
        client.connectToHost(QHostAddress::LocalHost, server.serverPort());
        if (!client.waitForConnected(1000)) return false;
        pump();
        int hello_offset = 0;
        if (fragmented_hello) {
            client.write(hello.left(3));
            client.flush();
            pump();
            hello_offset = 3;
        }
        client.write(hello.mid(hello_offset)
                     + (complete_before_partial ? body : QByteArray())
                     + body.left(split));
        client.flush();
        pump();
        client.write(body.mid(split));
        client.flush();
        pump();
        client.write(body);
        client.flush();
        pump();
        client.disconnectFromHost();
        pump();
    }
    worker.m_tcpServer = nullptr;
    const int expected = 2 * (complete_before_partial ? 3 : 2);
    std::cout << "split=" << split << " coalesced=" << complete_before_partial
              << " fragmented_hello=" << fragmented_hello << " received="
              << received << " expected=" << expected << '\n';
    return intact && received == expected && tapped == expected;
}

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    bool passed = true;
    for (int split : {3, 8, 23}) {
        for (bool coalesced : {false, true}) {
            for (bool fragmented : {false, true}) {
                passed = check(split, coalesced, fragmented) && passed;
            }
        }
    }
    return passed ? 0 : 1;
}
