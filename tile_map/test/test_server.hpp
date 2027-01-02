// *****************************************************************************
//
// Copyright (c) 2027, Southwest Research Institute® (SwRI®)
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//     * Neither the name of the Southwest Research Institute® (SwRI®) nor the
//       names of its contributors may be used to endorse or promote products
//       derived from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY
// DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
// ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
// SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//
// *****************************************************************************

#ifndef TEST_SERVER_HPP_
#define TEST_SERVER_HPP_

#include <gtest/gtest.h>
#include <QByteArray>
#include <QCoreApplication>
#include <QHostAddress>
#include <QMap>
#include <QObject>
#include <QString>
#include <QTcpServer>
#include <QTcpSocket>

#include <chrono>
#include <functional>
#include <thread>

/// How TestServer answers a request.
enum class Answer
{
  /// With what it has at that path, or 404 when there is nothing.
  Normal,
  /// As an overloaded server does, with 503.
  Busy,
  /// With 429, as for a client that has asked too often.
  TooManyRequests,
  /// With half of what it has, and then it closes the connection.
  CutShort,
  /// The same, but without having said how much was coming, so the client can't
  /// tell that there was more.
  CutShortWithoutLength,
  /// With nothing, while it keeps the connection open.
  Stall,
  /// With half of what it has, while it keeps the connection open.
  StallPartway,
};

/// A web server on this computer that can be told to fail and to recover.  It
/// runs in the event loop of the test.
class TestServer : public QObject
{
public:
  TestServer()
  {
    EXPECT_TRUE(server_.listen(QHostAddress::LocalHost));
    QObject::connect(&server_, &QTcpServer::newConnection, this, &TestServer::Accept);
  }

  QString Url(const QString & path) const
  {
    return QString("http://127.0.0.1:%1%2").arg(server_.serverPort()).arg(path);
  }

  /// Has @p body at @p path, which clients may keep for a day.
  void Serve(const QString & path, const QByteArray & body) {bodies_[path.toUtf8()] = body;}

  /// Sends clients that ask for @p from to @p to.
  void Redirect(const QString & from, const QString & to) {redirects_[from.toUtf8()] = to;}

  /// Answers the next @p requests requests like this, and then recovers.
  void AnswerNext(int requests, Answer answer)
  {
    abnormal_left_ = requests;
    abnormal_ = answer;
  }

  /// How many requests it has received.
  int Requests() const {return requests_;}

private:
  void Accept()
  {
    while (QTcpSocket * socket = server_.nextPendingConnection()) {
      QObject::connect(
        socket, &QTcpSocket::readyRead, this, [this, socket]() {Reply(socket);});
      QObject::connect(socket, &QTcpSocket::disconnected, socket, &QObject::deleteLater);
    }
  }

  void Reply(QTcpSocket * socket)
  {
    // The request starts with "GET /path?query HTTP/1.1".
    const QByteArray path = socket->readAll().split(' ').value(1).split('?').front();
    requests_++;
    Answer answer = Answer::Normal;
    if (abnormal_left_ > 0) {
      abnormal_left_--;
      answer = abnormal_;
    }

    const QByteArray nothing = "Content-Length: 0\r\nConnection: close\r\n\r\n";
    if (answer == Answer::Stall) {
      return;
    } else if (answer == Answer::Busy) {
      socket->write("HTTP/1.1 503 Service Unavailable\r\n" + nothing);
    } else if (answer == Answer::TooManyRequests) {
      socket->write("HTTP/1.1 429 Too Many Requests\r\n" + nothing);
    } else if (redirects_.contains(path)) {
      socket->write(
        "HTTP/1.1 302 Found\r\nLocation: " + Url(redirects_[path]).toUtf8() + "\r\n" + nothing);
    } else if (!bodies_.contains(path)) {
      socket->write("HTTP/1.1 404 Not Found\r\n" + nothing);
    } else {
      const QByteArray body = bodies_[path];
      QByteArray headers =
        "HTTP/1.1 200 OK\r\nCache-Control: max-age=86400\r\nConnection: close\r\n";
      if (answer != Answer::CutShortWithoutLength) {
        headers += "Content-Length: " + QByteArray::number(body.size()) + "\r\n";
      }
      socket->write(
        headers + "\r\n" + (answer == Answer::Normal ? body : body.left(body.size() / 2)));
      if (answer == Answer::StallPartway) {
        return;
      }
    }
    socket->disconnectFromHost();
  }

  QTcpServer server_;
  QMap<QByteArray, QByteArray> bodies_;
  QMap<QByteArray, QString> redirects_;
  Answer abnormal_ = Answer::Normal;
  int abnormal_left_ = 0;
  int requests_ = 0;
};

/// Runs the event loop, which delivers network replies, until @p done or
/// five seconds pass.
inline bool WaitFor(const std::function<bool()> & done)
{
  for (int tries = 0; tries < 1000; tries++) {
    if (done()) {
      return true;
    }
    QCoreApplication::processEvents();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return done();
}

#endif  // TEST_SERVER_HPP_
