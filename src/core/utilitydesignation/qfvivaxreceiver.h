#pragma once
#include <QObject>
#include <QByteArray>
#include <QString>
#include <type_traits>
#include <QBluetoothSocket>
#include <QTimer>
#include <QPointer>
#include <QDateTime>
#include <QVariantMap>
#include <QStringList>
#include <qgspointxy.h>
#include <qgscoordinatereferencesystem.h>
#include <QList>
#include <qgsvectorlayer.h>
#include "vivax_telemetry.hpp"
#include "vivax_line_capture.hpp"

// Prototype: explicitly configure source CRS and confirm altitude reference before writing.
class QfVivaxReceiver : public QObject
{
  Q_OBJECT
public:
  explicit QfVivaxReceiver(QObject *parent = nullptr);
  Q_INVOKABLE void connectReceiver(const QString &address);
  Q_INVOKABLE void disconnectReceiver();
  Q_INVOKABLE void startLine(const QString &sourceCrs, const QString &verticalReference,
                              const QString &antennaOffset, const QString &tiltOffset, const QString &grid, bool reconstructEllipsoid, bool gridConfirmed, bool altitudeConfirmed, const QString &utility,
                              bool preferQFieldGps, bool externalConfirmed, QObject *positioning, const QString &deviceName,
                              const QString &controlName, const QString &footUnit);
  Q_INVOKABLE QStringList surveyControlNames() const;
  Q_INVOKABLE void stopLine();
  Q_PROPERTY(bool checkingIn READ checkingIn NOTIFY armedChanged)
  bool checkingIn() const { return mEnabled&&mCheckIn; }
  Q_PROPERTY(QString lineId READ lineId NOTIFY lineChanged)
  Q_PROPERTY(int linePointCount READ linePointCount NOTIFY lineChanged)
  Q_PROPERTY(int lineUnknownDepthCount READ lineUnknownDepthCount NOTIFY lineChanged)
  Q_PROPERTY(int lineSkippedCount READ lineSkippedCount NOTIFY lineChanged)
  Q_PROPERTY(int lineFallbackCount READ lineFallbackCount NOTIFY lineChanged)
  QString lineId() const { return mLineId>0?QString::number(mLineId):QString(); }
  int linePointCount() const { return mLinePointCount; }
  int lineUnknownDepthCount() const { return mLineUnknownDepthCount; }
  int lineSkippedCount() const { return mLineSkippedCount; }
  int lineFallbackCount() const { return mLineFallbackCount; }
  Q_INVOKABLE void setRawArchiveEnabled(bool enabled) { if(!mEnabled) mRawArchiveEnabled=enabled; }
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
  void lineChanged();
  void checkInSaved(const QString &result);
  void captureWarning(const QString &reason);
  void positionFallback(const QString &reason);
  void streamLine(const QString &line);
  void status(const QString &message);
  void rawArchiveCountChanged(qint64 rawCount);
  void measurementUpdated(const QString &logNumber);
  void captured(const QString &serial, const QString &logNumber);
private:
  void setConnectionError(const QString &message);
  void resetStream();
  void feed(const QByteArray &bytes);
  void process(bool finish=false);
  void endLine(bool completed);
  bool syncLine(bool completed);
  void skipEvent(const QString &reason,int count=1);
  void handleFrame(const vivax::Frame &frame);
  bool flushArchive();
  bool appendArchive(QgsVectorLayer *layer, QList<QVariantMap> &rows, qint64 &count);
  void stopArchive();

  QPointer<QgsVectorLayer> mRawLayer;
  QList<QVariantMap> mRawRows;
  vivax::EventArchiveWindow<QVariantMap> mEventArchive;
  vivax::ArchiveFramer mArchiveFramer;
  QString mSession, mReceiverAddress;
  qint64 mSequence=0, mRawCount=0;
  bool mRawArchiveEnabled=false, mArchiveFailed=false;
  QDateTime mLastFlush;
  QPointer<QgsVectorLayer> mPointLayer, mLineLayer;
  bool mCheckIn=false, mControlUsFeet=false;
  QString mControlName;
  double mControlElevationFt=0;
  QgsPointXY mControlPoint;
  QgsCoordinateReferenceSystem mControlCrs;
  QString mLineUuid, mUtility, mVerticalReference, mLineStarted, mGeoidGrid, mGeoidPath;
  qint64 mLineId=0;
  int mLinePointCount=0, mLineUnknownDepthCount=0, mLineFallbackCount=0, mLineSkippedCount=0;
  double mAntennaOffset=0.0;
  std::optional<double> mTiltOffset;

  bool mPreferQFieldGps=false, mReconstructEllipsoid=true;
  QPointer<QObject> mQFieldPositioning;
  QString mExternalDeviceId,mExternalDeviceName,mExternalConfiguration;
  vivax::SurveySnapshot snapshotSurveyPosition() const;
  bool write(const vivax::LineEvent &event, bool &created, bool &invalidDepth, bool &unknownDepth, QString &fallbackReason, QString &skipReason);
  QBluetoothSocket *mSocket;
  QTimer mTimer;
  QTimer mConnectionTimer;
  QString mConnectionError;
  bool mPermissionPending = false;
  quint64 mConnectionAttempt = 0;
  bool mDataReceived = false;
  vivax::LineEventAssembler mCorrelator;
  QString mSourceCrs;
  bool mDiagnostics = false;
  bool mEnabled = false;
  bool mAltitudeConfirmed = false;
};
