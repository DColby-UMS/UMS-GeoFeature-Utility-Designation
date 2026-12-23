#include "qfvivaxreceiver.h"
#include "positioning/qfpositioning.h"
#include <QBluetoothAddress>
#include <QBluetoothLocalDevice>
#include <QCoreApplication>
#include <QPermissions>
#include <QBluetoothUuid>
#include <QBluetoothServiceInfo>
#include <QJsonObject>
#include <QJsonDocument>
#include <QUuid>
#include <QStringList>
#include <QSettings>
#include <QCryptographicHash>
#include <qgslinestring.h>
#include <optional>
#include <qgsfeaturerequest.h>
#include <qgsfeatureiterator.h>
#include <qgsvariantutils.h>
#include <qgsexpression.h>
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

namespace {
QString utcNow() { return QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs); }
QString normalizedCrs(QString s) {
  s=s.trimmed();
  bool number=false; s.toUInt(&number);
  if(number) s=QStringLiteral("EPSG:")+s;
  return s;
}
QString compactJson(const QJsonObject &o) { return QString::fromUtf8(QJsonDocument(o).toJson(QJsonDocument::Compact)); }
QVariant attributeValue(const vivax::Value &value) {
  return std::visit([](const auto &v)->QVariant {
    using T=std::decay_t<decltype(v)>;
    if constexpr(std::is_same_v<T,std::string>) return QString::fromStdString(v);
    else if constexpr(std::is_same_v<T,std::int64_t>) return QVariant::fromValue(static_cast<qlonglong>(v));
    else return QVariant(v);
  },value);
}
QgsVectorLayer *findLayer(const QString &name) {
  const auto layers=QgsProject::instance()->mapLayersByName(name);
  return layers.size()==1 ? qobject_cast<QgsVectorLayer *>(layers.first()) : nullptr;
}
bool hasFields(QgsVectorLayer *layer,const QStringList &fields) {
  if(!layer||!layer->isValid()||layer->isEditable()) return false;
  for(const auto &name:fields) if(layer->fields().indexFromName(name)<0) return false;
  return true;
}
// Compare settings throughout a line so a different receiver, datum/grid or
// pole height cannot silently be substituted mid-survey.
QString externalConfiguration(const QfPositioning *positioning) {
  if(!positioning||!positioning->coordinateTransformer()) return {};
  const auto *t=positioning->coordinateTransformer();
  return compactJson(QJsonObject{{"source_crs",t->sourceCrs().authid()},
    {"project_crs",t->destinationCrs().authid()},{"antenna_height_m",positioning->antennaHeight()},
    {"elevation_correction_mode",static_cast<int>(positioning->elevationCorrectionMode())},
    {"skip_altitude_transformation",t->skipAltitudeTransformation()},{"vertical_grid",t->verticalGrid()},{"delta_z",t->deltaZ()}});
}
} // namespace

QfVivaxReceiver::QfVivaxReceiver(QObject *parent) : QObject(parent), mSocket(new QBluetoothSocket(QBluetoothServiceInfo::RfcommProtocol, this))
{
  connect(QgsProject::instance(), &QgsProject::cleared, this, [this]{ endLine(false); disconnectReceiver(); });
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
      if(!mSession.isEmpty()) stopLine();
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
    stopLine();
    resetStream();
    if(!mArchiveFailed) emit status(QStringLiteral("Vivax disconnected; automatic capture stopped"));
  });
  connect(mSocket, &QBluetoothSocket::errorOccurred, this, [this](QBluetoothSocket::SocketError error){
    setConnectionError(QStringLiteral("%1 (Bluetooth error %2)").arg(mSocket->errorString()).arg(static_cast<int>(error)));
  });
  connect(&mTimer, &QTimer::timeout, this, [this]{ process(); });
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
  mArchiveFramer={};
  mEventArchive.reset();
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
  mReceiverAddress=device.toString();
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
  stopLine();
  mSocket->abort();
  resetStream();
  emit connectionChanged();
}
void QfVivaxReceiver::startLine(const QString &sourceCrs,const QString &verticalReference,
                                const QString &antennaOffset,bool altitudeConfirmed,const QString &utility,
                                bool preferQFieldGps,bool externalConfirmed,QObject *positioning,const QString &deviceName)
{
  if(mEnabled) return;
  if(!mSession.isEmpty() || mArchiveFailed || !mRawRows.isEmpty()) {
    emit status(QStringLiteral("Previous line/archive needs review before restarting")); return;
  }
  if(!connected()) { emit status(QStringLiteral("Connect the Vivax receiver first")); return; }
  bool offsetOk=false;
  const double offset=antennaOffset.trimmed().toDouble(&offsetOk);
  if(!altitudeConfirmed || verticalReference.trimmed().isEmpty() || !offsetOk ||
     !std::isfinite(offset)||offset<0||offset>20) {
    emit status(QStringLiteral("Verify GPS altitude datum, metre units and antenna-to-ground offset in settings")); return;
  }
  const auto *external=qobject_cast<QfPositioning *>(positioning);
  const auto externalId=external?external->deviceId():QString();
  const bool separateExternal=!externalId.isEmpty()&&!externalId.startsWith("file:",Qt::CaseInsensitive)&&
    (mReceiverAddress.isEmpty()||!externalId.contains(mReceiverAddress,Qt::CaseInsensitive));
  if(preferQFieldGps&&separateExternal&&!externalConfirmed) {
    emit status(QStringLiteral("Confirm QField external GPS ground elevation and matching vertical reference before capture")); return;
  }
  const QStringList types{"Telephone","FO","CATV","Gas","Water","Electric","Traffic Signal","Street Light","Sanitary","Storm","Irrigation"};
  if(!types.contains(utility)) { emit status(QStringLiteral("Select a utility type")); return; }
  const QgsCoordinateReferenceSystem source(normalizedCrs(sourceCrs));
  if(!source.isValid()||!source.isGeographic()) { emit status(QStringLiteral("Enter a valid geographic source CRS")); return; }
  auto *points=findLayer(QStringLiteral("Designation Points"));
  auto *lines=findLayer(QStringLiteral("Designation Lines"));
  const QStringList pointFields{"marker_type","marker_scaled_signal","marker_depth_mm","capture_session","captured_utc","source_crs","context_json",
      "utility_type","line_id","line_uuid","point_sequence","antenna_height_m","ground_elevation_m","utility_elevation_m","depth_valid"};
  const QStringList lineFields{"line_id","line_uuid","utility_type","point_count","created_utc","completed_utc"};
  if(!hasFields(points,pointFields)||!hasFields(lines,lineFields)||
     points->wkbType()!=Qgis::WkbType::PointZ||lines->wkbType()!=Qgis::WkbType::LineStringZ||
     !points->crs().isValid()||points->crs()!=lines->crs()) {
    emit status(QStringLiteral("Use Designation Points (PointZ) and Designation Lines (LineStringZ), matching CRS, writable and no active edits")); return;
  }
  for(const auto &[type,fields]:vivax::schema) for(const auto &field:fields) {
    if(points->fields().indexFromName(QString::fromLatin1(field.name))<0) {
      emit status(QStringLiteral("Missing point field: %1").arg(QString::fromLatin1(field.name))); return;
    }
  }
  mRawLayer=nullptr;
  if(mRawArchiveEnabled) {
    auto *raw=findLayer(QStringLiteral("Vivax Raw Data"));
    const QStringList fields{"session_id","sequence_no","received_utc","receiver_address","message_type","category","designator_serial","log_number","parse_status","raw_text","raw_hex"};
    if(!hasFields(raw,fields)||raw->isSpatial()) {
      emit status(QStringLiteral("Add Vivax Raw Data for optional diagnostics, or turn diagnostics off")); return;
    }
    mRawLayer=raw;
  }
  // A simple per-project visible number; UUID is the actual offline-safe join.
  // Check both layers (including unlined points) and reserve empty starts locally.
  const auto projectKey=QCryptographicHash::hash((QgsProject::instance()->fileName()+"|"+points->source()+"|"+lines->source()).toUtf8(),QCryptographicHash::Sha256).toHex();
  QSettings settings;
  const QString numberKey=QStringLiteral("umsDesignation/lineHighWater/")+QString::fromLatin1(projectKey);
  const qint64 last=std::max({qint64(0),settings.value(numberKey,0).toLongLong(),
    points->maximumValue(points->fields().indexFromName("line_id")).toLongLong(),
    lines->maximumValue(lines->fields().indexFromName("line_id")).toLongLong()});
  if(last==std::numeric_limits<qint64>::max()) { emit status(QStringLiteral("Line number exhausted")); return; }
  mLineId=last+1;
  settings.setValue(numberKey,mLineId); settings.sync();
  if(settings.status()!=QSettings::NoError) { emit status(QStringLiteral("Could not reserve numeric line ID")); return; }
  mLineUuid=QUuid::createUuid().toString(QUuid::WithoutBraces);
  mPointLayer=points; mLineLayer=lines; mUtility=utility;
  mVerticalReference=verticalReference.trimmed(); mAntennaOffset=offset;
  mLineStarted=utcNow(); mLinePointCount=0; mLineUnknownDepthCount=0; mLineFallbackCount=0;
  mPreferQFieldGps=preferQFieldGps;
  mQFieldPositioning=positioning;
  mExternalDeviceId=externalId;
  mExternalDeviceName=deviceName;
  mExternalConfiguration=externalConfiguration(external);
  mSession=QUuid::createUuid().toString(QUuid::WithoutBraces);
  mSequence=0; mRawCount=0; mLastFlush=QDateTime::currentDateTimeUtc();
  mEventArchive.reset(); mCorrelator.reset(); mArchiveFramer.discardPartial();
  mSourceCrs=normalizedCrs(sourceCrs); mAltitudeConfirmed=true; mEnabled=true;
  emit rawArchiveCountChanged(0); emit lineChanged(); emit armedChanged();
  if(mPreferQFieldGps) {
    const auto check=snapshotSurveyPosition();
    emit status(check.fix?QStringLiteral("Line %1 started: QField GPS preferred; press Vivax log button").arg(mLineId):
      QStringLiteral("Line %1 started: Vivax fallback until QField GPS is ready (%2)").arg(mLineId).arg(QString::fromStdString(check.unavailableReason)));
  } else emit status(QStringLiteral("Line %1 started; press receiver log button").arg(mLineId));
}

void QfVivaxReceiver::stopLine()
{
  if(mSession.isEmpty()) return;
  // A Stop press drains already-complete events without waiting for optional
  // packets; incomplete pairs are not synthesized.
  if(mEnabled) process(true);
  if(!mSession.isEmpty()) endLine(true);
}
void QfVivaxReceiver::endLine(bool completed)
{
  if(mSession.isEmpty()) return;
  const bool wasEnabled=mEnabled;
  mEnabled=false;
  const auto incomplete=mCorrelator.incomplete();
  const bool archiveOk=!mArchiveFailed && flushArchive();
  bool lineOk=true;
  if(completed && archiveOk) lineOk=syncLine(true);
  stopArchive();
  mPointLayer=nullptr; mLineLayer=nullptr; mQFieldPositioning=nullptr;
  if(wasEnabled) emit armedChanged();
  if(completed && archiveOk && lineOk) emit status(QStringLiteral("Line %1 stopped (%2 vertices; %3 unknown depth; %4 Vivax fallback)%5")
      .arg(mLineId).arg(mLinePointCount).arg(mLineUnknownDepthCount).arg(mLineFallbackCount).arg(incomplete?QStringLiteral("; incomplete receiver logs discarded"):QString()));
  // On error, retain the specific failure status, not a misleading success.
}
void QfVivaxReceiver::feed(const QByteArray &bytes)
{
  if(bytes.isEmpty() || !connected()) return;
  if(!mDataReceived) { mDataReceived=true; emit dataReceivedChanged(); }
  // Maintain framing even while OFF. Disabled frames cannot enter the correlator
  // or be written to the optional raw archive.
  for(const auto &frame:mArchiveFramer.feed(bytes.toStdString())) {
    const auto line=vivax::trimToken(frame.bytes);
    const auto kind=vivax::classify(line,frame.complete);
    if(mDiagnostics && !vivax::background(kind)) emit streamLine(QString::fromStdString(line));
    if(!mEnabled) continue;
    handleFrame(frame);
    if(mRawRows.size()>=100 && !flushArchive()) { endLine(false); break; }
  }
  process();
}
vivax::SurveySnapshot QfVivaxReceiver::snapshotSurveyPosition() const
{
  auto unavailable=[](const char *why){ return vivax::SurveySnapshot{std::nullopt,why}; };
  const auto *positioning=qobject_cast<QfPositioning *>(mQFieldPositioning.data());
  if(!positioning) return unavailable("QField positioning unavailable");
  const auto id=positioning->deviceId();
  if(id.isEmpty()||id.startsWith("file:",Qt::CaseInsensitive))
    return unavailable("No live external GNSS receiver selected in QField");
  if(id!=mExternalDeviceId) return unavailable("QField GNSS device changed; stop and start a new line");
  if(!mReceiverAddress.isEmpty()&&id.contains(mReceiverAddress,Qt::CaseInsensitive))
    return unavailable("QField positioning device is the Vivax, not a separate GNSS receiver");
  if(!positioning->active()||!positioning->valid()||
     (positioning->deviceSocketState()!=QAbstractSocket::ConnectedState&&
      positioning->deviceSocketState()!=QAbstractSocket::BoundState))
    return unavailable("QField external GPS disconnected or inactive");
  if(positioning->averagedPosition()) return unavailable("QField position averaging is active");
  const auto *transformer=positioning->coordinateTransformer();
  if(!transformer||!transformer->sourceCrs().isValid()||!transformer->sourceCrs().isGeographic()||
     transformer->sourceCrs().authid().isEmpty()||!transformer->destinationCrs().isValid())
    return unavailable("QField GPS coordinate reference unavailable");
  const auto configuration=externalConfiguration(positioning);
  if(configuration!=mExternalConfiguration)
    return unavailable("QField GPS correction settings changed; stop and start a new line");
  const auto info=positioning->positionInformation();
  if(!info.isValid()||info.fixStatus()!=QfGnssPositionInformation::Fix3D||
     !info.latitudeValid()||!info.longitudeValid()||!info.elevationValid()||
     !std::isfinite(info.elevation())||info.quality()<1||info.quality()>5)
    return unavailable("QField external GPS has no valid measured 3D fix");
  if(!info.utcDateTime().isValid()) return unavailable("QField GPS timestamp unavailable");
  const auto age=info.utcDateTime().msecsTo(QDateTime::currentDateTimeUtc());
  if(!vivax::freshSurveyAge(age)) return unavailable("QField GPS fix stale or timestamp out of sync");
  const auto projected=positioning->projectedPosition();
  if(projected.isEmpty()||!projected.is3D()||!std::isfinite(projected.z()))
    return unavailable("QField corrected ground elevation unavailable");

  vivax::SurveyFix fix;
  fix.lon=info.longitude(); fix.lat=info.latitude(); fix.ground=projected.z();
  // QField's NMEA receiver already applies antenna height (or receiver IMU
  // compensation) and its positioning transformer applies configured Z corrections.
  // Do not subtract any antenna height again.
  fix.antennaHeight=positioning->antennaHeight(); fix.imuCorrected=info.imuCorrection();
  fix.quality=info.quality(); fix.satellites=info.satellitesUsed(); fix.ageMs=age;
  if(info.haccValid()&&std::isfinite(info.hacc())&&info.hacc()>=0) fix.hacc=info.hacc();
  if(info.vaccValid()&&std::isfinite(info.vacc())&&info.vacc()>=0) fix.vacc=info.vacc();
  fix.sourceCrs=transformer->sourceCrs().authid().toStdString();
  fix.projectCrs=transformer->destinationCrs().authid().toStdString();
  fix.deviceId=id.toStdString(); fix.deviceName=mExternalDeviceName.toStdString();
  fix.utc=info.utcDateTime().toUTC().toString(Qt::ISODateWithMs).toStdString();
  fix.configuration=configuration.toStdString();
  if(!vivax::validSurveyFix(fix)) return unavailable("QField GPS position out of range");
  // Validate that the source XY can be projected into the exact capture layer
  // while the event is arriving, before selecting it in preference to fallback.
  if(!mPointLayer) return unavailable("Designation target unavailable");
  try {
    QgsCoordinateTransform transform(transformer->sourceCrs(),mPointLayer->crs(),QgsProject::instance());
    const auto xy=transform.transform(QgsPointXY(fix.lon,fix.lat));
    if(!std::isfinite(xy.x())||!std::isfinite(xy.y())) return unavailable("QField GPS coordinate transform failed");
  } catch(const QgsCsException &) { return unavailable("QField GPS coordinate transform failed"); }
  return {std::move(fix),{}};
}

void QfVivaxReceiver::handleFrame(const vivax::Frame &frame)
{
  if(!mEnabled) return;
  const auto line=vivax::trimToken(frame.bytes);
  const auto kind=vivax::classify(line,frame.complete);
  // Background/unknown packets never enter point correlation. While optional
  // archive is enabled they may be retained as diagnostic context around a log.
  const bool anchor=vivax::isEventAnchor(kind);
  const bool background=vivax::background(kind);
  if(!mRawArchiveEnabled && kind.category!="designation") return;
  const auto sequence=++mSequence;
  const auto received=utcNow();
  QString parseStatus=!frame.complete?QStringLiteral("fragment"):background?QStringLiteral("background"):QStringLiteral("raw_only");
  QVariant serial,log;
  std::optional<vivax::Message> message;
  std::optional<vivax::Key> key;
  if(kind.category=="designation") {
    try {
      message=vivax::parseLineMessage(line);
      key=vivax::Key{std::get<std::string>(message->attributes.at("designator_serial")),std::get<std::int64_t>(message->attributes.at("log_number"))};
      serial=QString::fromStdString(key->first);
      log=QVariant::fromValue(static_cast<qlonglong>(key->second));
      parseStatus="parsed";
    } catch(const std::exception &e) {
      message.reset(); key.reset();
      parseStatus=QStringLiteral("parse_error: %1").arg(QString::fromUtf8(e.what()));
      emit status(QStringLiteral("%1: %2").arg(QString::fromStdString(kind.type),parseStatus));
    }
  }
  if(mRawArchiveEnabled) {
    QVariantMap raw{{"session_id",mSession},{"sequence_no",QVariant::fromValue(sequence)},{"received_utc",received},{"receiver_address",mReceiverAddress},{"message_type",QString::fromStdString(kind.type)},{"category",QString::fromStdString(kind.category)},{"designator_serial",serial},{"log_number",log},{"parse_status",parseStatus}};
    const auto bytes=QByteArray::fromStdString(frame.bytes);
    raw.insert("raw_text",QString::fromUtf8(bytes));
    raw.insert("raw_hex",QString::fromLatin1(bytes.toHex()));
    // Context association is temporal only. Do not assign an event's serial
    // or log number to unkeyed GUIDE, NMEA, or unknown messages.
    for(auto &entry:mEventArchive.ingest(std::move(raw),frame.bytes.size(),anchor,
                                        vivax::Clock::now(),mEnabled)) {
      if(entry.context)
        entry.row.insert("parse_status",QStringLiteral("event_context: ")+entry.row.value("parse_status").toString());
      mRawRows.append(std::move(entry.row));
    }
  }
  if(message && key) {
    try {
      const auto survey=mPreferQFieldGps&&(message->type=="LOC3"||message->type=="GPS3")?
        snapshotSurveyPosition():vivax::SurveySnapshot{};
      if(!mCorrelator.ingest(*message,vivax::Clock::now(),received.toStdString(),survey))
        emit status(QStringLiteral("Optional packet not safely associated; retained if diagnostics enabled"));
    } catch(const std::exception &e) {
      emit status(QString::fromUtf8(e.what()));
      endLine(false);
    }
  }
}
bool QfVivaxReceiver::appendArchive(QgsVectorLayer *layer,QList<QVariantMap> &rows,qint64 &count)
{
  if(rows.isEmpty()) return true;
  if(!layer || !layer->isValid() || layer->isEditable() || !layer->startEditing()) return false;
  QgsFeatureList features;
  for(const auto &row:rows) {
    QgsFeature f(layer->fields());
    for(auto i=row.constBegin();i!=row.constEnd();++i) {
      if(!f.setAttribute(i.key(),i.value())) { layer->rollBack(); return false; }
    }
    features.append(f);
  }
  if(!layer->addFeatures(features)) { layer->rollBack(); return false; }
  if(!layer->commitChanges()) { layer->rollBack(); return false; }
  count+=rows.size(); rows.clear(); return true;
}
bool QfVivaxReceiver::flushArchive()
{
  if(mArchiveFailed) return false;
  if(mRawRows.isEmpty()) return true;
  if(!appendArchive(mRawLayer.data(),mRawRows,mRawCount)) {
    mArchiveFailed=true; mEnabled=false; emit armedChanged();
    emit rawArchiveCountChanged(mRawCount);
    emit status(QStringLiteral("Optional raw archive save failed; capture stopped. Unsaved rows: %1. Do not restart until reviewed.").arg(mRawRows.size()));
    return false;
  }
  emit rawArchiveCountChanged(mRawCount);
  mLastFlush=QDateTime::currentDateTimeUtc();
  return true;
}
void QfVivaxReceiver::stopArchive()
{
  // Do not turn an incomplete frame into an event when capture is turned OFF.
  if(!mSession.isEmpty() && !mArchiveFailed) flushArchive();
  mRawLayer=nullptr;
  mEventArchive.reset();
  mSession.clear();
  mCorrelator.reset();
  mArchiveFramer.discardPartial();
}
// Rebuild only the current UUID's line from its durable, valid PointZ rows.
// This is deliberate: offline feature IDs can change, UUID joins do not.
bool QfVivaxReceiver::syncLine(bool completed)
{
  auto fail=[this](const QString &why){ emit status(QStringLiteral("Line %1 needs GIS review: %2. Saved points retained.").arg(mLineId).arg(why)); return false; };
  auto *points=mPointLayer.data(); auto *lines=mLineLayer.data();
  if(!points||!lines||!points->isValid()||!lines->isValid()||points->isEditable()||lines->isEditable()||
     points->crs()!=lines->crs()||lines->wkbType()!=Qgis::WkbType::LineStringZ)
    return fail(QStringLiteral("Point or line layer unavailable or changed"));
  const QString filter=QStringLiteral("\"line_uuid\" = %1").arg(QgsExpression::quotedString(mLineUuid));
  std::map<qint64,QgsPoint> ordered;
  auto pit=points->getFeatures(QgsFeatureRequest().setFilterExpression(filter));
  QgsFeature point;
  int unknownDepthCount=0;
  while(pit.nextFeature(point)) {
    const auto valid=point.attribute("depth_valid");
    const auto depth=point.attribute("depth_m");
    bool numericDepth=false;
    const double depthValue=depth.toDouble(&numericDepth);
    const bool unknown=!QgsVariantUtils::isNull(valid)&&valid.toInt()==0&&
      (QgsVariantUtils::isNull(depth)||(numericDepth&&depthValue==0.0))&&
      QgsVariantUtils::isNull(point.attribute("utility_elevation_m"));
    if(valid.toInt()!=1&&!unknown) {
      if(!point.hasGeometry()) continue; // historical invalid-depth record
      pit.close(); return fail(QStringLiteral("Unexpected unverified depth geometry"));
    }
    const auto geom=point.geometry();
    const auto *p=dynamic_cast<const QgsPoint *>(geom.constGet());
    const auto seq=point.attribute("point_sequence").toLongLong();
    if(!p||!std::isfinite(p->x())||!std::isfinite(p->y())||!std::isfinite(p->z())||
       seq<=0||!ordered.emplace(seq,*p).second) { pit.close();return fail(QStringLiteral("Invalid or repeated PointZ sequence")); }
    if(unknown) {
      bool groundOk=false;
      const auto ground=point.attribute("ground_elevation_m");
      const double groundZ=ground.toDouble(&groundOk);
      if(QgsVariantUtils::isNull(ground)||!groundOk||!std::isfinite(groundZ)||std::abs(p->z()-groundZ)>1e-6) {
        pit.close(); return fail(QStringLiteral("Unknown-depth vertex must use its ground elevation"));
      }
      ++unknownDepthCount;
    }
  }
  pit.close();
  if(ordered.size()!=static_cast<std::size_t>(mLinePointCount)) return fail(QStringLiteral("Point count mismatch"));
  if(ordered.size()<2) return true; // a single point is intentionally not a line
  QgsPointSequence vertices;
  for(const auto &[seq,p]:ordered) vertices.append(p);
  QgsGeometry geometry(new QgsLineString(vertices));
  QgsFeature existing,other;
  auto lit=lines->getFeatures(QgsFeatureRequest().setFilterExpression(filter));
  const bool exists=lit.nextFeature(existing);
  if(exists&&lit.nextFeature(other)) { lit.close();return fail(QStringLiteral("Duplicate system line identifier")); }
  lit.close();
  const QVariantMap values{{"line_id",mLineId},{"line_uuid",mLineUuid},{"utility_type",mUtility},
      {"point_count",static_cast<int>(vertices.size())},{"created_utc",mLineStarted},
      {"completed_utc",completed?QVariant(utcNow()):QVariant()}};
  QgsAttributeMap attrs;
  for(auto i=values.constBegin();i!=values.constEnd();++i) {
    const int idx=lines->fields().indexFromName(i.key());
    if(idx<0) return fail(QStringLiteral("Line schema changed"));
    attrs.insert(idx,i.value());
  }
  // Optional quality summary; existing GeoPackages without this field still work.
  const int unknownIndex=lines->fields().indexFromName("unknown_depth_count");
  if(unknownIndex>=0) attrs.insert(unknownIndex,unknownDepthCount);
  if(!lines->startEditing()) return fail(QStringLiteral("Cannot start line editing"));
  bool ok=false;
  if(exists) ok=lines->changeGeometry(existing.id(),geometry)&&lines->changeAttributeValues(existing.id(),attrs);
  else {
    auto feature=QgsVectorLayerUtils::createFeature(lines,geometry,attrs);
    ok=lines->addFeature(feature);
  }
  if(!ok||!lines->commitChanges()) {
    const auto error=lines->commitErrors().join(QStringLiteral("; "));
    lines->rollBack(); return fail(QStringLiteral("Line commit failed: ")+error);
  }
  lines->triggerRepaint(); return true;
}
void QfVivaxReceiver::process(bool finish)
{
  if(!mEnabled) return;
  const auto now=vivax::Clock::now();
  if(!mRawRows.isEmpty() && (finish||mRawRows.size()>=100 || mLastFlush.msecsTo(QDateTime::currentDateTimeUtc())>=1000)) {
    if(!flushArchive()) {endLine(false); return;}
  }
  if(mCorrelator.expire(now)>0) {
    emit status(QStringLiteral("Incomplete receiver event expired; line stopped to avoid bridging missing points"));
    endLine(false); return;
  }
  for(const auto &event:mCorrelator.takeReady(now,finish)) {
    if(!mEnabled) break;
    try {
      if(!flushArchive()) { endLine(false); return; }
      bool created=false,invalidDepth=false,unknownDepth=false;
      QString fallbackReason;
      if(!write(event,created,invalidDepth,unknownDepth,fallbackReason)) { endLine(false); return; }
      if(created) {
        if(invalidDepth) {
          emit status(QStringLiteral("Invalid depth; measurement saved without geometry. Line stopped; start a new line after review."));
          endLine(false); return;
        }
        ++mLinePointCount;
        if(unknownDepth) ++mLineUnknownDepthCount;
        if(!fallbackReason.isEmpty()) ++mLineFallbackCount;
        emit lineChanged();
        if(!syncLine(false)) { endLine(false); return; }
        emit captured(QString::fromStdString(event.record.key.first),QString::number(static_cast<qlonglong>(event.record.key.second)));
        if(!fallbackReason.isEmpty()) {
          emit positionFallback(fallbackReason);
          emit status(QStringLiteral("Vivax fallback: %1%2").arg(fallbackReason,
            unknownDepth?QStringLiteral("; unknown depth uses ground Z"):QString()));
        } else if(unknownDepth) emit status(QStringLiteral("Unknown depth: point and line vertex saved at ground elevation (placeholder)"));
      }
    } catch(const std::exception &e) { emit status(QString::fromUtf8(e.what())); endLine(false); return; }
  }
}
bool QfVivaxReceiver::write(const vivax::LineEvent &event, bool &created, bool &invalidDepth, bool &unknownDepth, QString &fallbackReason)
{
  const auto &record=event.record;
  created=false; invalidDepth=false; unknownDepth=false; fallbackReason.clear();
  if(!mEnabled) return false;
  auto fail=[this](const QString &s){ emit status(s); return false; };
  if(!mAltitudeConfirmed) return fail(QStringLiteral("Confirm source altitude reference before capture"));
  auto *layer=mPointLayer.data();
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
  const auto selected=vivax::selectPositionSource(mPreferQFieldGps,event.survey);
  const bool external=selected==vivax::PositionSource::QFieldGps;
  const bool fallback=selected==vivax::PositionSource::VivaxFallback;
  const QString positionSource=external?QStringLiteral("QField GPS"):fallback?QStringLiteral("Vivax fallback"):QStringLiteral("Vivax");
  if(fallback) fallbackReason=event.survey.unavailableReason.empty()?QStringLiteral("QField GPS position invalid"):QString::fromStdString(event.survey.unavailableReason);
  vivax::Position p{};
  QString actualCrs=mSourceCrs;
  QVariant positionTime, horizontalAccuracy, verticalAccuracy;
  QVariant usedAntennaHeight=mAntennaOffset;
  int quality=0;
  if(external) {
    const auto &fix=*event.survey.fix;
    p={fix.lon,fix.lat,fix.ground}; actualCrs=QString::fromStdString(fix.sourceCrs);
    quality=fix.quality;
    positionTime=QString::fromStdString(fix.utc);
    if(fix.hacc) horizontalAccuracy=*fix.hacc;
    if(fix.vacc) verticalAccuracy=*fix.vacc;
    usedAntennaHeight=fix.imuCorrected?QVariant():QVariant(fix.antennaHeight);
  } else {
    try { p=vivax::position(record.attributes,"gps_"); }
    catch(const std::exception &e) {
      return fail(fallback?QStringLiteral("QField GPS unavailable (%1); Vivax fallback invalid: %2").arg(fallbackReason,QString::fromUtf8(e.what())):QString::fromUtf8(e.what()));
    }
    quality=static_cast<int>(std::get<std::int64_t>(record.attributes.at("gps_fix")));
  }
  QgsCoordinateReferenceSystem source(actualCrs);
  if(!source.isValid() || !source.isGeographic() || !layer->crs().isValid()) return fail(QStringLiteral("Valid geographic source and target CRS required"));
  const auto depth=vivax::measuredDepth(record.attributes);
  // External ground elevation is already corrected by QField. Preserve every
  // raw Vivax field and never apply the Vivax antenna offset to external Z.
  const auto vertical=vivax::estimateElevation(p.alt,external?0.0:mAntennaOffset,depth);
  unknownDepth=vertical.unknownDepth;
  invalidDepth=!vertical.geometryElevation().has_value();
  QgsCoordinateTransform transform(source,layer->crs(),QgsProject::instance());
  QgsPointXY xy;
  try { xy=transform.transform(QgsPointXY(p.lon,p.lat)); }
  catch(const QgsCsException &){ return fail(QStringLiteral("Coordinate transform failed")); }
  if(!std::isfinite(xy.x())||!std::isfinite(xy.y())) return fail(QStringLiteral("Non-finite transformed position"));
  QgsAttributeMap attrs;
  for(const auto &[name,value]:record.attributes){
    const int i=layer->fields().indexFromName(QString::fromStdString(name));
    if(i<0) continue;
    attrs.insert(i,std::visit([](const auto &v)->QVariant { using T=std::decay_t<decltype(v)>; if constexpr(std::is_same_v<T,std::string>) return QString::fromStdString(v); else if constexpr(std::is_same_v<T,std::int64_t>) return QVariant::fromValue(static_cast<qlonglong>(v)); else return QVariant(v); },value));
  }
  // Suppress retransmissions across lines and app sessions using the
  // receiver log key plus GPS date/time; a reused log number with a new timestamp
  // is still a new event. Do not create a duplicate row or increment the counter.
  const auto gpsDate=QString::fromStdString(std::get<std::string>(record.attributes.at("gps_date")));
  const auto gpsTime=QString::fromStdString(std::get<std::string>(record.attributes.at("gps_time")));
  const QString filter=QStringLiteral("\"designator_serial\" = %1 AND \"log_number\" = %2 AND \"gps_date\" = %3 AND \"gps_time\" = %4")
    .arg(QgsExpression::quotedString(QString::fromStdString(record.key.first)),QString::number(static_cast<qlonglong>(record.key.second)),QgsExpression::quotedString(gpsDate),QgsExpression::quotedString(gpsTime));
  QgsFeature existing;
  auto iterator=layer->getFeatures(QgsFeatureRequest().setFilterExpression(filter).setLimit(1));
  if(iterator.nextFeature(existing)) {
    iterator.close();
    emit status(QStringLiteral("Receiver log already saved; duplicate ignored"));
    return true;
  }
  iterator.close();
  const QString capturedUtc=QString::fromStdString(event.receivedUtc);
  QJsonObject context{{"association","receiver_serial_log_gps_date_time"},{"event_received_utc",capturedUtc},
      {"vertical_reference",mVerticalReference},{"position_source",positionSource},
      {"preferred_position_source",mPreferQFieldGps?"QField GPS":"Vivax"},
      {"position_fix",quality},{"position_lon",p.lon},{"position_lat",p.lat},{"position_crs",actualCrs},
      {"vivax_gps_source_crs",mSourceCrs},{"vivax_antenna_offset_m",mAntennaOffset},
      {"z_method",unknownDepth?"ground_elevation_placeholder_unknown_depth":invalidDepth?"no_geometry_invalid_depth":
        external?"qfield_survey_ground_z_minus_em_depth":"gps3_minus_verified_offset_minus_em_depth"},
      {"depth_reference",unknownDepth?"unknown":invalidDepth?"invalid":"estimated_em_field_center"}};
  if(fallback) context.insert("position_fallback_reason",fallbackReason);
  if(external) {
    const auto &fix=*event.survey.fix;
    context.insert("qfield_gps",QJsonObject{{"device_id",QString::fromStdString(fix.deviceId)},
       {"device_name",QString::fromStdString(fix.deviceName)},{"fix_utc",QString::fromStdString(fix.utc)},
       {"fix_age_ms",static_cast<double>(fix.ageMs)},{"satellites_used",fix.satellites},
       {"hacc_m",QJsonValue::fromVariant(horizontalAccuracy)},{"vacc_m",QJsonValue::fromVariant(verticalAccuracy)},
       {"qfield_ground_z_m",fix.ground},{"project_crs",QString::fromStdString(fix.projectCrs)},
       {"imu_corrected",fix.imuCorrected},{"configuration",QJsonDocument::fromJson(QByteArray::fromStdString(fix.configuration)).object()}});
  }
  const QVariantMap extra{{"capture_session",mSession},{"captured_utc",capturedUtc},{"source_crs",actualCrs},{"context_json",compactJson(context)},
      {"utility_type",mUtility},{"line_id",mLineId},{"line_uuid",mLineUuid},{"point_sequence",mLinePointCount+1},
      {"antenna_height_m",usedAntennaHeight},{"ground_elevation_m",vertical.ground},
      {"utility_elevation_m",vertical.utility?QVariant(*vertical.utility):QVariant()},{"depth_valid",vertical.utility?1:0}};
  for(auto i=extra.constBegin();i!=extra.constEnd();++i) {
    const int index=layer->fields().indexFromName(i.key());
    if(index<0) return fail(QStringLiteral("Designation Points schema changed during capture"));
    attrs.insert(index,i.value());
  }
  // New, optional GIS columns; the required context_json always stores provenance.
  const QVariantMap provenance{{"position_source",positionSource},{"position_fix",quality},
      {"position_utc",positionTime},{"position_hacc_m",horizontalAccuracy},{"position_vacc_m",verticalAccuracy},
      {"position_fallback_reason",fallback?QVariant(fallbackReason):QVariant()}};
  for(auto i=provenance.constBegin();i!=provenance.constEnd();++i) {
    const int idx=layer->fields().indexFromName(i.key());
    if(idx>=0) attrs.insert(idx,i.value());
  }
  // Unknown depth uses ground elevation for geometry only. Preserve the
  // receiver's zero or NULL and the NULL estimated utility elevation.
  QgsGeometry geometry;
  if(const auto z=vertical.geometryElevation()) geometry=QgsGeometry(new QgsPoint(xy.x(),xy.y(),*z));
  auto feature=QgsVectorLayerUtils::createFeature(layer,geometry,attrs);
  if(!depth) feature.setAttribute(layer->fields().indexFromName("depth_m"),QVariant());
  if(!vertical.utility) feature.setAttribute(layer->fields().indexFromName("utility_elevation_m"),QVariant());
  if(QgsVariantUtils::isNull(usedAntennaHeight)) feature.setAttribute(layer->fields().indexFromName("antenna_height_m"),QVariant());
  for(auto i=provenance.constBegin();i!=provenance.constEnd();++i) {
    const int idx=layer->fields().indexFromName(i.key());
    if(idx>=0) feature.setAttribute(idx,i.value());
  }
  if(!layer->startEditing()) return fail(QStringLiteral("Cannot start editing"));
  if(!layer->addFeature(feature)){ layer->rollBack(); return fail(QStringLiteral("Cannot add designation point")); }
  if(!layer->commitChanges()){ const auto error=layer->commitErrors().join(QStringLiteral("; ")); layer->rollBack(); return fail(QStringLiteral("Commit failed; capture disabled to prevent duplicate retry: ")+error); }
  layer->triggerRepaint(); created=true; return true;
}
