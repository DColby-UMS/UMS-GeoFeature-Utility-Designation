#include "qfvivaxreceiver.h"
#include <QBluetoothAddress>
#include <QBluetoothLocalDevice>
#include <QCoreApplication>
#include <QPermissions>
#include <QBluetoothUuid>
#include <QBluetoothServiceInfo>
#include <qgsproject.h>
#include <qgsvectorlayer.h>
#include <qgsvectorlayerutils.h>
#include <qgscoordinatetransform.h>
#include <qgsgeometry.h>
#include <qgspoint.h>
#include <qgsfields.h>
#include <qgsfeature.h>
#include <qgswkbtypes.h>
#include <qgsexception.h>

QfVivaxReceiver::QfVivaxReceiver(QObject *parent) : QObject(parent), mSocket(new QBluetoothSocket(QBluetoothServiceInfo::RfcommProtocol, this))
{
  connect(QgsProject::instance(), &QgsProject::cleared, this, [this]{ configureCapture({}, false, false); disconnectReceiver(); });
  mConnectionTimer.setSingleShot(true);
  mConnectionTimer.setInterval(20000);
  connect(&mConnectionTimer, &QTimer::timeout, this, [this]{
    if(!connected()) {
      const QString error=mConnectionError.isEmpty() ? QStringLiteral("Bluetooth connection timed out. Check pairing, receiver settings and other connected applications.") : mConnectionError;
      disconnectReceiver();
      setConnectionError(error);
    }
  });
  connect(mSocket, &QBluetoothSocket::stateChanged, this, [this](QBluetoothSocket::SocketState state){
    if(state==QBluetoothSocket::SocketState::UnconnectedState) {
      mConnectionTimer.stop();
      if(mEnabled) configureCapture({}, false, false);
      resetStream();
    }
    emit connectionChanged();
  });
  connect(mSocket, &QBluetoothSocket::readyRead, this, [this]{ feed(mSocket->readAll()); });
  connect(mSocket, &QBluetoothSocket::connected, this, [this]{
    mConnectionTimer.stop();
    setConnectionError({});
    emit status(QStringLiteral("Vivax connected; waiting for Bluetooth data"));
  });
  connect(mSocket, &QBluetoothSocket::disconnected, this, [this]{
    mConnectionTimer.stop();
    configureCapture({}, false, false);
    resetStream();
    emit status(QStringLiteral("Vivax disconnected; automatic capture stopped"));
  });
  connect(mSocket, &QBluetoothSocket::errorOccurred, this, [this](QBluetoothSocket::SocketError error){
    setConnectionError(QStringLiteral("%1 (Bluetooth error %2)").arg(mSocket->errorString()).arg(static_cast<int>(error)));
  });
  connect(&mTimer, &QTimer::timeout, this, &QfVivaxReceiver::process);
  mTimer.start(250);
}
bool QfVivaxReceiver::connected() const { return mSocket->state() == QBluetoothSocket::SocketState::ConnectedState; }
bool QfVivaxReceiver::connecting() const {
  return mPermissionPending || (!connected() && mSocket->state()!=QBluetoothSocket::SocketState::UnconnectedState);
}
QString QfVivaxReceiver::connectionState() const {
  if(mPermissionPending) return tr("Waiting for Bluetooth permission");
  switch(mSocket->state()) {
    case QBluetoothSocket::SocketState::ServiceLookupState: return tr("Finding serial port service");
    case QBluetoothSocket::SocketState::ConnectingState: return tr("Connecting");
    case QBluetoothSocket::SocketState::ConnectedState: return tr("Connected");
    case QBluetoothSocket::SocketState::ClosingState: return tr("Disconnecting");
    default: return tr("Disconnected");
  }
}
void QfVivaxReceiver::setConnectionError(const QString &message) {
  if(mConnectionError==message) return;
  mConnectionError=message;
  emit connectionErrorChanged();
}
void QfVivaxReceiver::resetStream() {
  mDiagnosticFramer={};
  if(mDataReceived) {
    mDataReceived=false;
    emit dataReceivedChanged();
  }
}
void QfVivaxReceiver::connectReceiver(const QString &address)
{
  if(connected() || connecting()) return;
  setConnectionError({});
  resetStream();
  QBluetoothPermission permission;
  permission.setCommunicationModes(QBluetoothPermission::Access);
  const auto permissionStatus = QCoreApplication::instance()->checkPermission(permission);
  if(permissionStatus == Qt::PermissionStatus::Undetermined) {
    const auto attempt=++mConnectionAttempt;
    mPermissionPending=true;
    emit connectionChanged();
    QCoreApplication::instance()->requestPermission(permission, this, [this,address,attempt](const QPermission &result){
      if(attempt!=mConnectionAttempt) return;
      mPermissionPending=false;
      emit connectionChanged();
      if(result.status()==Qt::PermissionStatus::Granted) connectReceiver(address);
      else setConnectionError(QStringLiteral("Bluetooth permission denied. Allow Nearby devices in Android app settings."));
    }); return;
  }
  if(permissionStatus != Qt::PermissionStatus::Granted) { setConnectionError(QStringLiteral("Bluetooth permission denied. Allow Nearby devices in Android app settings.")); return; }
  QBluetoothAddress device(address.trimmed());
  if(device.isNull()) { setConnectionError(QStringLiteral("Invalid Bluetooth address")); return; }
  QBluetoothLocalDevice localDevice;
  if(!localDevice.isValid() || localDevice.hostMode()==QBluetoothLocalDevice::HostPoweredOff) {
    setConnectionError(QStringLiteral("Turn on Bluetooth in Android settings."));
    return;
  }
  if(localDevice.pairingStatus(device)==QBluetoothLocalDevice::Unpaired) {
    setConnectionError(QStringLiteral("Receiver is not paired. Pair it in Android Bluetooth settings, then reconnect."));
    return;
  }
  emit status(QStringLiteral("Connecting to Vivax receiver..."));
  mConnectionTimer.start();
  mSocket->connectToService(device, QBluetoothUuid(QBluetoothUuid::ServiceClassUuid::SerialPort), QBluetoothSocket::ReadWrite);
  if(!connected() && !connecting()) {
    mConnectionTimer.stop();
    if(mConnectionError.isEmpty()) setConnectionError(QStringLiteral("Bluetooth connection could not start."));
  }
}
void QfVivaxReceiver::disconnectReceiver(){
  ++mConnectionAttempt;
  mPermissionPending=false;
  mConnectionTimer.stop();
  configureCapture({}, false, false);
  mSocket->abort();
  resetStream();
  emit connectionChanged();
}
void QfVivaxReceiver::configureCapture(const QString &sourceCrs, bool altitudeConfirmed, bool enabled)
{
  if(enabled) {
    if(!connected()) { emit status(QStringLiteral("Connect the Vivax receiver first")); return; }
    if(!altitudeConfirmed) { emit status(QStringLiteral("Confirm the GPS altitude reference first")); return; }
    const QgsCoordinateReferenceSystem source(sourceCrs.trimmed());
    if(!source.isValid() || !source.isGeographic()) { emit status(QStringLiteral("Enter a valid geographic source CRS")); return; }
    const auto layers=QgsProject::instance()->mapLayersByName(QStringLiteral("Designation Points"));
    if(layers.size()!=1) { emit status(QStringLiteral("Open a project with exactly one Designation Points layer")); return; }
    auto *layer=qobject_cast<QgsVectorLayer *>(layers.first());
    if(!layer || !layer->isValid() || layer->wkbType()!=Qgis::WkbType::PointZ || layer->isEditable() || !layer->crs().isValid()) {
      emit status(QStringLiteral("Designation Points must be a valid PointZ layer with a valid CRS and no active edit session")); return;
    }
    for(const auto &[type,fields]:vivax::schema) for(const auto &field:fields) {
      const QString name=QString::fromLatin1(field.name);
      if(name=="marker_scaled_signal" || name=="marker_depth_mm") continue;
      if(layer->fields().indexFromName(name)<0) { emit status(QStringLiteral("Missing field: %1").arg(name)); return; }
    }
  }
  mSourceCrs=sourceCrs.trimmed(); mAltitudeConfirmed=altitudeConfirmed; mEnabled=enabled;
  emit armedChanged();
  mCorrelator.reset(); mFramer={};
  emit status(enabled ? QStringLiteral("Automatic capture enabled; press the log button on the receiver") : QStringLiteral("Automatic capture disabled"));
}
void QfVivaxReceiver::feed(const QByteArray &bytes)
{
  if(bytes.isEmpty() || !connected()) return;
  if(!mDataReceived) {
    mDataReceived=true;
    emit dataReceivedChanged();
  }
  if(mDiagnostics) for(const auto &line:mDiagnosticFramer.feed(bytes.toStdString())) {
    if(line.rfind("LOG,GUIDE,",0)!=0 && line.rfind("GUIDE,",0)!=0) emit streamLine(QString::fromStdString(line));
  }
  if(!mEnabled) return;
  for(const auto &line:mFramer.feed(bytes.toStdString())) {
    if(line.rfind("LOG,GUIDE,",0)==0 || line.rfind("GUIDE,",0)==0) continue;
    try { mCorrelator.ingest(vivax::parse(line),vivax::Clock::now()); }
    catch(const std::exception &e){ emit status(QString::fromUtf8(e.what())); }
  }
  process();
}
void QfVivaxReceiver::process()
{
  if(!mEnabled) return;
  const auto now=vivax::Clock::now();
  for(const auto &key:mCorrelator.expire(now)) emit status(QStringLiteral("Designation expired: %1").arg(static_cast<qlonglong>(key.second)));
  for(const auto &record:mCorrelator.ready(now)) {
    if(!mEnabled) break;
    try { if(write(record)){ mCorrelator.acknowledge(record.key); emit captured(QString::fromStdString(record.key.first),QString::number(static_cast<qlonglong>(record.key.second))); } }
    catch(const std::exception &e){ emit status(QString::fromUtf8(e.what())); }
  }
}
bool QfVivaxReceiver::write(const vivax::Record &record)
{
  auto fail=[this](const QString &s){ emit status(s); return false; };
  if(!mAltitudeConfirmed) return fail(QStringLiteral("Confirm source altitude reference before capture"));
  const auto layers=QgsProject::instance()->mapLayersByName(QStringLiteral("Designation Points"));
  if(layers.size()!=1) return fail(QStringLiteral("Exactly one Designation Points layer required"));
  auto *layer=qobject_cast<QgsVectorLayer *>(layers.first());
  if(!layer || !layer->isValid() || layer->wkbType()!=Qgis::WkbType::PointZ || layer->isEditable()) return fail(QStringLiteral("Target must be valid PointZ and not already editing"));
  for(const auto &[type,fields]:vivax::schema) {
   for(const auto &field:fields) {
      const QString name=QString::fromLatin1(field.name);

      if(name=="marker_scaled_signal" || name=="marker_depth_mm")
         continue;

      if(layer->fields().indexFromName(name)<0)
         return fail(QStringLiteral("Missing field: %1").arg(name));
   }
}
  QgsCoordinateReferenceSystem source(mSourceCrs);
  if(!source.isValid() || !source.isGeographic() || !layer->crs().isValid()) return fail(QStringLiteral("Valid geographic source and target CRS required"));
  // GPS antenna position only; no implicit tilt correction or depth subtraction.
  const auto p=vivax::position(record.attributes,"gps_");
  QgsCoordinateTransform transform(source,layer->crs(),QgsProject::instance());
  QgsPointXY xy;
  try { xy=transform.transform(QgsPointXY(p.lon,p.lat)); }
  catch(const QgsCsException &){ return fail(QStringLiteral("Coordinate transform failed")); }
  QgsAttributeMap attrs;
  for(const auto &[name,value]:record.attributes){
    const int i=layer->fields().indexFromName(QString::fromStdString(name));
    if(i<0) continue;
    attrs.insert(i,std::visit([](const auto &v)->QVariant { using T=std::decay_t<decltype(v)>; if constexpr(std::is_same_v<T,std::string>) return QString::fromStdString(v); else if constexpr(std::is_same_v<T,std::int64_t>) return QVariant::fromValue(static_cast<qlonglong>(v)); else return QVariant(v); },value));
  }
  QgsGeometry geometry(new QgsPoint(xy.x(),xy.y(),p.alt));
  auto feature=QgsVectorLayerUtils::createFeature(layer,geometry,attrs);
  if(!layer->startEditing()) return fail(QStringLiteral("Cannot start editing"));
  if(!layer->addFeature(feature)){ layer->rollBack(); return fail(QStringLiteral("Cannot add designation point")); }
  if(!layer->commitChanges()){ const auto error=layer->commitErrors().join(QStringLiteral("; ")); layer->rollBack(); mEnabled=false; emit armedChanged(); return fail(QStringLiteral("Commit failed; capture disabled to prevent duplicate retry: ")+error); }
  layer->triggerRepaint(); return true;
}
