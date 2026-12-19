#pragma once
#include <QObject>
#include <QByteArray>
#include <QString>
#include <type_traits>
#include <QBluetoothSocket>
#include <QTimer>
#include "vivax_capture.hpp"

// Prototype: explicitly configure source CRS and confirm altitude reference before writing.
class QfVivaxReceiver : public QObject
{
  Q_OBJECT
public:
  explicit QfVivaxReceiver(QObject *parent = nullptr);
  Q_INVOKABLE void connectReceiver(const QString &address);
  Q_INVOKABLE void disconnectReceiver();
  Q_INVOKABLE void configureCapture(const QString &sourceCrs, bool altitudeConfirmed, bool enabled);
  Q_INVOKABLE void setDiagnostics(bool enabled) { mDiagnostics = enabled; }
  Q_PROPERTY(bool connected READ connected NOTIFY connectionChanged)
  Q_PROPERTY(bool armed READ armed NOTIFY armedChanged)
  Q_PROPERTY(bool connecting READ connecting NOTIFY connectionChanged)
  Q_PROPERTY(QString connectionState READ connectionState NOTIFY connectionChanged)
  Q_PROPERTY(QString connectionError READ connectionError NOTIFY connectionErrorChanged)
  Q_PROPERTY(bool dataReceived READ dataReceived NOTIFY dataReceivedChanged)
  bool connected() const;
  bool connecting() const;
  QString connectionState() const;
  QString connectionError() const { return mConnectionError; }
  bool dataReceived() const { return mDataReceived; }
  bool armed() const { return mEnabled; }
signals:
  void connectionChanged();
  void connectionErrorChanged();
  void dataReceivedChanged();
  void armedChanged();
  void streamLine(const QString &line);
  void status(const QString &message);
  void captured(const QString &serial, const QString &logNumber);
private:
  void setConnectionError(const QString &message);
  void resetStream();
  void feed(const QByteArray &bytes);
  void process();
  bool write(const vivax::Record &record);
  QBluetoothSocket *mSocket;
  QTimer mTimer;
  QTimer mConnectionTimer;
  QString mConnectionError;
  bool mPermissionPending = false;
  quint64 mConnectionAttempt = 0;
  bool mDataReceived = false;
  vivax::Framer mFramer;
  vivax::Correlator mCorrelator;
  QString mSourceCrs;
  bool mDiagnostics = false;
  vivax::Framer mDiagnosticFramer;
  bool mEnabled = false;
  bool mAltitudeConfirmed = false;
};
