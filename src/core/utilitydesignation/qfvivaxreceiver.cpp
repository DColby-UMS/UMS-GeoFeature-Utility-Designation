#include "qfvivaxreceiver.h"
#include <QBluetoothAddress>
#include <QBluetoothLocalDevice>
#include <QCoreApplication>
#include <QPermissions>
#include <QBluetoothUuid>
#include <QBluetoothServiceInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QUuid>
#include <QStringList>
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
QJsonObject parsedTokens(const std::string &line,const vivax::PacketType &kind) {
  const auto tokens=vivax::telemetryTokens(line);
  QJsonArray all;
  for(const auto &t:tokens) all.append(QString::fromStdString(t));
  QJsonObject out{{QStringLiteral("tokens"),all}};
  QStringList names;
  int start=0;
  if(kind.category=="guidance") {
    start=tokens[0]=="LOG"?2:1;
    names=QStringList{"compass_deg","offset_direction","transverse_deg","depth_mm","current_ma","scaled_signal","gain_db"};
  } else if(kind.category=="nmea") {
    start=1;
    const auto suffix=QString::fromStdString(kind.type).right(3);
    if(suffix=="GGA") names=QStringList{"utc","latitude_ddmm","latitude_hemi","longitude_dddmm","longitude_hemi","fix","satellites","hdop","altitude","altitude_unit","geoid_sep","geoid_unit","dgps_age","station_id"};
    else if(suffix=="RMC") names=QStringList{"utc","status","latitude_ddmm","latitude_hemi","longitude_dddmm","longitude_hemi","speed_knots","course_deg","date","mag_var","mag_var_hemi","mode","navigation_status"};
    else if(suffix=="GSA") {
      names=QStringList{"selection_mode","fix_type"};
      for(int n=1;n<=12;++n) names.append(QStringLiteral("satellite_%1").arg(n));
      names.append(QStringList{"pdop","hdop","vdop","system_id"});
    } else if(suffix=="GST") names=QStringList{"utc","rms","semi_major_m","semi_minor_m","orientation_deg","sd_lat_m","sd_lon_m","sd_alt_m"};
    // Standard checksum: verify without interpreting coordinates as an event.
    const auto star=line.rfind('*');
    if(star!=std::string::npos && star+3==line.size() && !line.empty() && line[0]=='$') {
      unsigned char sum=0; for(std::size_t i=1;i<star;++i) sum^=static_cast<unsigned char>(line[i]);
      bool ok=false; const auto expected=QString::fromStdString(line.substr(star+1)).toUInt(&ok,16);
      out.insert("checksum_valid",ok&&expected==sum);
    }
  }
  QJsonObject named;
  for(int i=0;i<names.size() && static_cast<std::size_t>(i+start)<tokens.size();++i) {
    QString value=QString::fromStdString(tokens[i+start]);
    if(kind.category=="nmea" && value.contains('*')) value=value.section('*',0,0);
    named.insert(names[i],value.isEmpty()?QJsonValue(QJsonValue::Null):QJsonValue(value));
  }
  if(!named.isEmpty()) out.insert("fields",named);
  return out;
}
} // namespace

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
    if(!mArchiveFailed) emit status(QStringLiteral("Vivax disconnected; automatic capture stopped"));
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
    const QgsCoordinateReferenceSystem source(normalizedCrs(sourceCrs));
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
    if(!mSession.isEmpty()) stopArchive();
    if(mArchiveFailed || !mRawRows.isEmpty() || !mTelemetryRows.isEmpty()) {
      emit status(QStringLiteral("Previous archive write failed; restart only after reviewing unsaved data and project storage")); return;
    }
    if(!hasFields(layer,{"marker_scaled_signal","marker_depth_mm","capture_session","captured_utc","source_crs","context_json"})) {
      emit status(QStringLiteral("Upgrade the Designation Points layer to the Test 04 schema")); return;
    }
    auto *raw=findLayer(QStringLiteral("Vivax Raw Data"));
    auto *telemetry=findLayer(QStringLiteral("Vivax Telemetry"));
    const QStringList common{"session_id","sequence_no","received_utc","receiver_address","message_type","category","designator_serial","log_number","parse_status"};
    QStringList rawFields=common; rawFields.append(QStringList{"raw_text","raw_hex"});
    QStringList telemetryFields=common; telemetryFields.append(QStringList{"payload_json"});
    if(!hasFields(raw,rawFields)||!hasFields(telemetry,telemetryFields)||raw->isSpatial()||telemetry->isSpatial()) {
      emit status(QStringLiteral("Add the Test 04 Vivax Raw Data and Vivax Telemetry tables to the project (nonspatial, no active edits)")); return;
    }
    mRawLayer=raw; mTelemetryLayer=telemetry;
    mSession=QUuid::createUuid().toString(QUuid::WithoutBraces);
    mSequence=0; mRawCount=0; mTelemetryCount=0;
    mArchiveFramer={}; mLatestBackground={}; mEventContexts.clear(); mOptional.clear(); mSaved.clear();
    mLastFlush=QDateTime::currentDateTimeUtc();
    emit archiveCountsChanged(0,0);
  } else {
    stopArchive();
    if(mArchiveFailed) { mEnabled=false; emit armedChanged(); return; }
  }
  mSourceCrs=normalizedCrs(sourceCrs); mAltitudeConfirmed=altitudeConfirmed; mEnabled=enabled;
  emit armedChanged();
  mCorrelator.reset(); mFramer={};
  emit status(enabled ? QStringLiteral("Automatic capture enabled; press the log button on the receiver") : QStringLiteral("Automatic capture disabled"));
}
void QfVivaxReceiver::feed(const QByteArray &bytes)
{
  if(bytes.isEmpty() || !connected()) return;
  if(!mDataReceived) { mDataReceived=true; emit dataReceivedChanged(); }
  if(!mEnabled) {
    if(mDiagnostics) for(const auto &line:mDiagnosticFramer.feed(bytes.toStdString())) {
      if(!vivax::background(vivax::classify(line))) emit streamLine(QString::fromStdString(line));
    }
    return;
  }
  for(const auto &frame:mArchiveFramer.feed(bytes.toStdString())) {
    if(!mEnabled) break;
    handleFrame(frame);
    if(mRawRows.size()>=100 && !flushArchive()) break;
  }
  process();
}
void QfVivaxReceiver::handleFrame(const vivax::Frame &frame)
{
  const auto line=vivax::trimToken(frame.bytes);
  const auto kind=vivax::classify(line,frame.complete);
  const bool background=vivax::background(kind);
  const auto sequence=++mSequence;
  const auto received=utcNow();
  QJsonObject payload=parsedTokens(line,kind);
  QString parseStatus=background?QStringLiteral("background"):QStringLiteral("raw_only");
  QVariant serial,log;
  std::optional<vivax::Message> message;
  std::optional<vivax::Key> key;
  if(kind.category=="designation") {
    try {
      // The existing parser uses the verified Format 3 schema; marker fields are optional.
      message=vivax::parse(line);
      key=vivax::Key{std::get<std::string>(message->attributes.at("designator_serial")),std::get<std::int64_t>(message->attributes.at("log_number"))};
      serial=QString::fromStdString(key->first);
      log=QVariant::fromValue(static_cast<qlonglong>(key->second));
      QJsonObject fields;
      for(const auto &[name,value]:message->attributes) fields.insert(QString::fromStdString(name),QJsonValue::fromVariant(attributeValue(value)));
      payload.insert("fields",fields);
      parseStatus="parsed";
    } catch(const std::exception &e) {
      message.reset(); key.reset();
      parseStatus=QStringLiteral("parse_error: %1").arg(QString::fromUtf8(e.what()));
      emit status(QStringLiteral("%1: %2").arg(QString::fromStdString(kind.type),parseStatus));
    }
  } else if(!frame.complete) parseStatus="fragment";
  if(background) {
    QJsonObject snapshot{{"received_utc",received},{"sequence_no",QJsonValue(static_cast<qint64>(sequence))},{"raw",QString::fromStdString(line)},{"payload",payload}};
    const auto name=QString::fromStdString(kind.type);
    // Only the observed guidance and standard position/quality sentences enter point context.
    if(name=="GUIDE" || name.endsWith("GGA") || name.endsWith("RMC") || name.endsWith("GSA") || name.endsWith("GST"))
      mLatestBackground.insert(name,snapshot);
  }
  if(vivax::archivePacket(kind,mContinuousRecording)) {
    const QVariantMap common{{"session_id",mSession},{"sequence_no",QVariant::fromValue(sequence)},{"received_utc",received},{"receiver_address",mReceiverAddress},{"message_type",QString::fromStdString(kind.type)},{"category",QString::fromStdString(kind.category)},{"designator_serial",serial},{"log_number",log},{"parse_status",parseStatus}};
    QVariantMap raw=common,telemetry=common;
    const auto bytes=QByteArray::fromStdString(frame.bytes);
    raw.insert("raw_text",QString::fromUtf8(bytes));
    raw.insert("raw_hex",QString::fromLatin1(bytes.toHex()));
    telemetry.insert("payload_json",compactJson(payload));
    mRawRows.append(raw); mTelemetryRows.append(telemetry);
  }
  if(mDiagnostics && !background) emit streamLine(QString::fromStdString(line));
  if(message && key) {
    if(mSaved.count(*key)) {
      if(message->type=="TLT3" || message->type=="ML_DEPTH1") {
        if(flushArchive() && updateOptional(*key,message->attributes)) emit measurementUpdated(QString::number(static_cast<qlonglong>(key->second)));
      }
      return;
    }
    try {
      mCorrelator.ingest(*message,vivax::Clock::now());
      if(message->type=="TLT3" || message->type=="ML_DEPTH1")
        mOptional[*key].insert(message->attributes.begin(),message->attributes.end());
      if(!mEventContexts.count(*key) && (message->type=="LOC3"||message->type=="GPS3")) {
        QJsonObject recent;
        const auto now=QDateTime::fromString(received,Qt::ISODateWithMs);
        for(auto i=mLatestBackground.begin();i!=mLatestBackground.end();++i) {
          auto value=i.value().toObject();
          const auto when=QDateTime::fromString(value.value("received_utc").toString(),Qt::ISODateWithMs);
          const auto age=when.msecsTo(now);
          if(when.isValid() && age>=0 && age<=5000) {
            value.insert("age_ms",QJsonValue(age)); recent.insert(i.key(),value);
          }
        }
        mEventContexts[*key]=QJsonObject{{"association","last_received_before_first_primary_message"},{"event_received_utc",received},{"background",recent}};
      }
    } catch(const std::exception &e) { emit status(QString::fromUtf8(e.what())); }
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
  if(!appendArchive(mRawLayer.data(),mRawRows,mRawCount)||!appendArchive(mTelemetryLayer.data(),mTelemetryRows,mTelemetryCount)) {
    mArchiveFailed=true; mEnabled=false; emit armedChanged();
    emit archiveCountsChanged(mRawCount,mTelemetryCount);
    emit status(QStringLiteral("Archive save failed; capture stopped. Unsaved raw rows: %1, telemetry rows: %2. Do not restart until reviewed.").arg(mRawRows.size()).arg(mTelemetryRows.size()));
    return false;
  }
  emit archiveCountsChanged(mRawCount,mTelemetryCount);
  mLastFlush=QDateTime::currentDateTimeUtc();
  return true;
}
void QfVivaxReceiver::stopArchive()
{
  if(!mSession.isEmpty() && !mArchiveFailed) {
    for(const auto &frame:mArchiveFramer.finish()) handleFrame(frame);
    flushArchive();
  }
  mRawLayer=nullptr; mTelemetryLayer=nullptr;
  mSession.clear(); mLatestBackground={}; mOptional.clear(); mEventContexts.clear(); mSaved.clear();
}
bool QfVivaxReceiver::updateOptional(const vivax::Key &key,const vivax::Attributes &values)
{
  auto *layer=findLayer(QStringLiteral("Designation Points"));
  if(!layer || !layer->isValid() || layer->isEditable()) { emit status(QStringLiteral("Late measurement archived but point cannot be edited")); return false; }
  const QString filter=QStringLiteral("\"capture_session\" = %1 AND \"designator_serial\" = %2 AND \"log_number\" = %3")
    .arg(QgsExpression::quotedString(mSession),QgsExpression::quotedString(QString::fromStdString(key.first)),QString::number(static_cast<qlonglong>(key.second)));
  QgsFeature f,other;
  auto iterator=layer->getFeatures(QgsFeatureRequest().setFilterExpression(filter));
  if(!iterator.nextFeature(f)||iterator.nextFeature(other)) { emit status(QStringLiteral("Late measurement archived; target point not unique")); return false; }
  iterator.close();
  QgsAttributeMap changes;
  for(const auto &[name,value]:values) {
    if(name=="log_number"||name=="designator_serial") continue;
    const int i=layer->fields().indexFromName(QString::fromStdString(name));
    if(i<0) continue;
    const QVariant incoming=attributeValue(value), existing=f.attribute(i);
    if(QgsVariantUtils::isNull(existing)) changes.insert(i,incoming);
    else if(existing!=incoming) { emit status(QStringLiteral("Conflicting late measurement archived; existing point unchanged")); return false; }
  }
  if(changes.isEmpty()) return false;
  if(!layer->startEditing()) return false;
  if(!layer->changeAttributeValues(f.id(),changes) || !layer->commitChanges()) {
    layer->rollBack(); mEnabled=false; emit armedChanged(); emit status(QStringLiteral("Late measurement update failed; raw data retained and capture stopped")); return false;
  }
  layer->triggerRepaint(); return true;
}
void QfVivaxReceiver::process()
{
  if(!mEnabled) return;
  const auto now=vivax::Clock::now();
  if(!mRawRows.isEmpty() && (mRawRows.size()>=100 || mLastFlush.msecsTo(QDateTime::currentDateTimeUtc())>=1000))
    if(!flushArchive()) return;
  for(const auto &key:mCorrelator.expire(now)) {
    mEventContexts.erase(key); mOptional.erase(key);
    emit status(QStringLiteral("Designation expired: %1").arg(static_cast<qlonglong>(key.second)));
  }
  for(const auto &record:mCorrelator.ready(now)) {
    if(!mEnabled) break;
    try {
      if(!flushArchive()) return;
      auto complete=record;
      const auto optional=mOptional.find(record.key);
      if(optional!=mOptional.end()) complete.attributes.insert(optional->second.begin(),optional->second.end());
      if(write(complete)) {
        mSaved.insert(record.key); mEventContexts.erase(record.key); mOptional.erase(record.key);
        mCorrelator.acknowledge(record.key);
        emit captured(QString::fromStdString(record.key.first),QString::number(static_cast<qlonglong>(record.key.second)));
      }
    }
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
  const auto ctx=mEventContexts.find(record.key);
  const QJsonObject context=ctx==mEventContexts.end()?QJsonObject():ctx->second;
  const QVariantMap extra{{"capture_session",mSession},{"captured_utc",context.value("event_received_utc").toString(utcNow())},{"source_crs",mSourceCrs},{"context_json",compactJson(context)}};
  for(auto i=extra.constBegin();i!=extra.constEnd();++i) {
    const int index=layer->fields().indexFromName(i.key());
    if(index<0) return fail(QStringLiteral("Test 04 schema changed during capture"));
    attrs.insert(index,i.value());
  }
  QgsGeometry geometry(new QgsPoint(xy.x(),xy.y(),p.alt));
  auto feature=QgsVectorLayerUtils::createFeature(layer,geometry,attrs);
  if(!layer->startEditing()) return fail(QStringLiteral("Cannot start editing"));
  if(!layer->addFeature(feature)){ layer->rollBack(); return fail(QStringLiteral("Cannot add designation point")); }
  if(!layer->commitChanges()){ const auto error=layer->commitErrors().join(QStringLiteral("; ")); layer->rollBack(); mEnabled=false; emit armedChanged(); return fail(QStringLiteral("Commit failed; capture disabled to prevent duplicate retry: ")+error); }
  layer->triggerRepaint(); return true;
}
