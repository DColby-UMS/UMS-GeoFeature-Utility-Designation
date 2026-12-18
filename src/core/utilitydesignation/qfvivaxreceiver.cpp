#include "qfvivaxreceiver.h"
#include <QBluetoothAddress>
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
  connect(mSocket, &QBluetoothSocket::stateChanged, this, [this](QBluetoothSocket::SocketState){ emit connectionChanged(); });
  connect(mSocket, &QBluetoothSocket::readyRead, this, [this]{ feed(mSocket->readAll()); });
  connect(mSocket, &QBluetoothSocket::connected, this, [this]{ emit status(QStringLiteral("Vivax connected")); });
  connect(mSocket, &QBluetoothSocket::disconnected, this, [this]{ configureCapture({}, false, false); emit status(QStringLiteral("Vivax disconnected; pending records cleared")); });
  connect(mSocket, &QBluetoothSocket::errorOccurred, this, [this](QBluetoothSocket::SocketError){ emit status(mSocket->errorString()); });
  connect(&mTimer, &QTimer::timeout, this, &QfVivaxReceiver::process);
  mTimer.start(250);
}
bool QfVivaxReceiver::connected() const { return mSocket->state() == QBluetoothSocket::SocketState::ConnectedState; }
void QfVivaxReceiver::connectReceiver(const QString &address)
{
  if(mSocket->state()!=QBluetoothSocket::SocketState::UnconnectedState) { emit status(QStringLiteral("Disconnect first")); return; }
  QBluetoothPermission permission;
  permission.setCommunicationModes(QBluetoothPermission::Access);
  const auto permissionStatus = QCoreApplication::instance()->checkPermission(permission);
  if(permissionStatus == Qt::PermissionStatus::Undetermined) {
    QCoreApplication::instance()->requestPermission(permission, this, [this,address](const QPermission &result){
      if(result.status()==Qt::PermissionStatus::Granted) connectReceiver(address);
      else emit status(QStringLiteral("Bluetooth permission denied"));
    }); return;
  }
  if(permissionStatus != Qt::PermissionStatus::Granted) { emit status(QStringLiteral("Bluetooth permission denied")); return; }
  QBluetoothAddress device(address);
  if(device.isNull()) { emit status(QStringLiteral("Invalid Bluetooth address")); return; }
  mSocket->connectToService(device, QBluetoothUuid(QBluetoothUuid::ServiceClassUuid::SerialPort), QBluetoothSocket::ReadWrite);
}
void QfVivaxReceiver::disconnectReceiver(){ mSocket->close(); mDiagnosticFramer={}; }
void QfVivaxReceiver::configureCapture(const QString &sourceCrs, bool altitudeConfirmed, bool enabled)
{
  if(enabled && (!connected() || !altitudeConfirmed || !QgsCoordinateReferenceSystem(sourceCrs).isGeographic())) {
    emit status(QStringLiteral("Connect and confirm a valid geographic source CRS and altitude reference first")); return;
  }
  mSourceCrs=sourceCrs; mAltitudeConfirmed=altitudeConfirmed; mEnabled=enabled;
  emit armedChanged();
  mCorrelator.reset(); mFramer={};
}
void QfVivaxReceiver::feed(const QByteArray &bytes)
{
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
    attrs.insert(i,std::visit([](const auto &v)->QVariant { using T=std::decay_t<decltype(v)>; if constexpr(std::is_same_v<T,std::string>) return QString::fromStdString(v); else if constexpr(std::is_same_v<T,std::int64_t>) return QVariant::fromValue(static_cast<qlonglong>(v)); else return QVariant(v); },value));
  }
  QgsGeometry geometry(new QgsPoint(xy.x(),xy.y(),p.alt));
  auto feature=QgsVectorLayerUtils::createFeature(layer,geometry,attrs);
  if(!layer->startEditing()) return fail(QStringLiteral("Cannot start editing"));
  if(!layer->addFeature(feature)){ layer->rollBack(); return fail(QStringLiteral("Cannot add designation point")); }
  if(!layer->commitChanges()){ const auto error=layer->commitErrors().join(QStringLiteral("; ")); layer->rollBack(); mEnabled=false; emit armedChanged(); return fail(QStringLiteral("Commit failed; capture disabled to prevent duplicate retry: ")+error); }
  layer->triggerRepaint(); return true;
}
