#pragma once
#include "vivax_capture.hpp"
#include "vivax_geoid.hpp"
#include "vivax_telemetry.hpp"
#include <deque>
#include <tuple>
#include <limits>
#include <algorithm>

namespace vivax {
// LOC3 depth may be explicitly missing. Validate all other fields with the
// existing protocol parser, leaving the received raw packet unchanged.
inline Message parseLineMessage(const std::string &line) {
  const auto tokens=telemetryTokens(line);
  if(tokens.size()>6&&tokens[0]=="LOG"&&tokens[1]=="LOC3") {
    auto depth=tokens[5];
    std::transform(depth.begin(),depth.end(),depth.begin(),
                   [](unsigned char c){return static_cast<char>(std::tolower(c));});
    if(depth.empty()||depth=="null") {
      std::size_t start=0;
      for(int i=0;i<5;++i) start=line.find(',',start)+1;
      const auto end=line.find(',',start);
      auto message=parse(line.substr(0,start)+"0"+line.substr(end));
      message.attributes.erase("depth_m");
      return message;
    }
  }
  return parse(line);
}
inline std::optional<double> measuredDepth(const Attributes &attributes) {
  const auto it=attributes.find("depth_m");
  if(it==attributes.end()) return std::nullopt;
  return std::get<double>(it->second);
}
// A frozen QField survey position at receipt of the first primary event packet.
// The app never uses a later position from the optional-packet settling period.
struct SurveyFix {
  double lon=0,lat=0,ground=0;
  double antennaHeight=0;
  bool imuCorrected=false;
  int quality=0,satellites=0;
  std::int64_t ageMs=0;
  std::optional<double> hacc,vacc;
  std::string sourceCrs,projectCrs,deviceId,deviceName,utc,configuration;
};
struct SurveySnapshot {
  std::optional<SurveyFix> fix;
  std::string unavailableReason;
};
inline bool freshSurveyAge(std::int64_t ageMs) { return ageMs>=-1000&&ageMs<=3000; }
inline bool validSurveyFix(const SurveyFix &fix) {
  return std::isfinite(fix.lon)&&std::abs(fix.lon)<=180&&
    std::isfinite(fix.lat)&&std::abs(fix.lat)<=90&&std::isfinite(fix.ground)&&
    fix.quality>=1&&fix.quality<=5&&freshSurveyAge(fix.ageMs);
}
enum class PositionSource { Vivax, QFieldGps, VivaxFallback };
inline PositionSource selectPositionSource(bool preferExternal,const SurveySnapshot &survey) {
  if(!preferExternal) return PositionSource::Vivax;
  return survey.fix&&validSurveyFix(*survey.fix)?PositionSource::QFieldGps:PositionSource::VivaxFallback;
}
using EventKey=std::tuple<std::string,std::int64_t,std::string,std::string>;
struct LineEvent {
  Record record;
  EventKey identity;
  std::string receivedUtc;
  Clock::time_point first,paired;
  SurveySnapshot survey;
};
inline bool positionPacket(const std::string &type) { return type=="GPS3"||type=="TLT3"; }
inline std::string positionPrefix(const std::string &type) { return type=="TLT3"?"tilt_":"gps_"; }
inline EventKey positionIdentity(const Key &key,const Attributes &a,const std::string &prefix) {
  return {key.first,key.second,std::get<std::string>(a.at(prefix+"date")),
          std::get<std::string>(a.at(prefix+"time"))};
}
inline EventKey eventIdentity(const Record &r) {
  return positionIdentity(r.key,r.attributes,r.attributes.count("gps_date")?"gps_":"tilt_");
}
struct ReceiverPosition { Position position; std::string prefix; int quality; };
inline ReceiverPosition receiverPosition(const Attributes &a) {
  // Never synthesize GPS3 fields from TLT3. Prefer valid native GPS3 for
  // backwards compatibility; TLT3 is a full position packet in its own right.
  for(const std::string prefix:{"gps_","tilt_"}) {
    if(!a.count(prefix+"fix")) continue;
    try {
      return {position(a,prefix),prefix,static_cast<int>(std::get<std::int64_t>(a.at(prefix+"fix")))};
    } catch(const std::exception &) {}
  }
  throw std::invalid_argument("No valid measured GPS3 or TLT3 position (fix 1-5)");
}
inline std::optional<double> reportedGeoid(const Attributes &a,const ReceiverPosition &r) {
  const auto it=a.find(r.prefix+"geoid_m");
  if(it==a.end()) return std::nullopt;
  const auto *n=std::get_if<double>(&it->second);
  return n&&std::isfinite(*n)?std::optional<double>(*n):std::nullopt;
}
// LOC3 has no timestamp. Pair it with GPS3 OR TLT3 by receiver/log number
// within a short window, then deduplicate by the native position date/time.
class LineEventAssembler {
  struct Partial {
    std::map<std::string,Attributes> parts;
    Clock::time_point first;
    std::string utc;
    SurveySnapshot survey;
  };
  std::map<Key,Partial> pending;
  std::deque<LineEvent> complete;
  std::map<EventKey,Attributes> seen;
  std::set<Key> pairedKeys;
  static constexpr auto pairWindow=std::chrono::seconds(5);
  static constexpr auto settle=std::chrono::milliseconds(1500);
public:
  void reset() { pending.clear(); complete.clear(); seen.clear(); pairedKeys.clear(); }
  std::size_t incomplete() const { return pending.size(); }
  std::size_t discardIncomplete() { const auto n=pending.size(); pending.clear(); return n; }
  std::size_t expire(Clock::time_point now) {
    std::size_t n=0;
    for(auto it=pending.begin();it!=pending.end();) {
      if(now-it->second.first>pairWindow) {it=pending.erase(it); ++n;} else ++it;
    }
    return n;
  }
  // Returns false for optional packets that cannot be associated safely.
  bool ingest(const Message &m,Clock::time_point now,const std::string &utc,SurveySnapshot survey={}) {
    const Key k{std::get<std::string>(m.attributes.at("designator_serial")),
                std::get<std::int64_t>(m.attributes.at("log_number"))};
    const bool primary=m.type=="LOC3"||positionPacket(m.type);
    if(!primary) {
      if(m.type!="ML_DEPTH1") return false;
      // Optional data has no common event timestamp in all firmware modes.
      // Do not attach a late packet when the same key has been reused or when
      // new primary parts for that key are arriving.
      auto pendingIt=pending.find(k);
      LineEvent *candidate=nullptr;
      for(auto &e:complete) if(e.record.key==k) {
        if(candidate) return false;
        candidate=&e;
      }
      if(pendingIt!=pending.end()) {
        if(candidate||pairedKeys.count(k)) return false;
        auto &parts=pendingIt->second.parts;
        const auto it=parts.find(m.type);
        if(it!=parts.end()) return it->second==m.attributes;
        parts.emplace(m.type,m.attributes);
        return true;
      }
      if(!candidate||now-candidate->paired>settle) return false;
      // For a reused log key, optional association is uncertain even if only
      // one event is waiting, so archive rather than guess.
      std::size_t prior=0;
      for(const auto &[id,loc]:seen)
        if(std::get<0>(id)==k.first&&std::get<1>(id)==k.second) ++prior;
      if(prior!=1) return false;
      for(const auto &[name,value]:m.attributes) {
        const auto it=candidate->record.attributes.find(name);
        if(it!=candidate->record.attributes.end()&&it->second!=value) return false;
      }
      candidate->record.attributes.insert(m.attributes.begin(),m.attributes.end());
      return true;
    }
    // Ignore already-known GPS timestamps before they can pair with a new LOC.
    // A matching retransmitted LOC may be discarded with its old GPS, while
    // a different pending LOC remains waiting for its own new timestamp.
    if(positionPacket(m.type)) {
      const auto prefix=positionPrefix(m.type);
      const auto id=positionIdentity(k,m.attributes,prefix);
      const auto old=seen.find(id);
      if(old!=seen.end()) {
        // A second position protocol for precisely the same log and timestamp
        // enriches the waiting event but never creates another vertex.
        for(auto &e:complete) if(e.identity==id&&now-e.paired<=settle) {
          for(const auto &[name,value]:m.attributes) {
            const auto it=e.record.attributes.find(name);
            if(it!=e.record.attributes.end()&&it->second!=value) return false;
          }
          e.record.attributes.insert(m.attributes.begin(),m.attributes.end());
          if(m.type=="TLT3") e.record.hasTilt=true;
          break;
        }
        const auto p=pending.find(k);
        if(p!=pending.end()&&p->second.parts.count("LOC3")&&p->second.parts.at("LOC3")==old->second
           &&!p->second.parts.count("GPS3")&&!p->second.parts.count("TLT3"))
          pending.erase(p);
        return true;
      }
      if(pending.count(k)) {
        auto &parts=pending.at(k).parts;
        for(const std::string other:{"GPS3","TLT3"}) if(other!=m.type&&parts.count(other)&&
          positionIdentity(k,parts.at(other),positionPrefix(other))!=id) {
          pending.erase(k);
          throw std::runtime_error("Conflicting GPS3/TLT3 timestamps; ambiguous event discarded");
        }
      }
    }
    if(pending.count(k)&&now-pending.at(k).first>pairWindow) {
      pending.erase(k); throw std::runtime_error("Receiver event timed out before matching packet");
    }
    if(!pending.count(k)&&pending.size()>=1024) throw std::runtime_error("pending event capacity");
    auto &p=pending.try_emplace(k,Partial{{},now,utc,{}}).first->second;
    auto it=p.parts.find(m.type);
    if(it!=p.parts.end()) {
      if(it->second==m.attributes) return true;
      pending.erase(k);
      throw std::runtime_error("Ambiguous repeated packet before matching position/LOC; event discarded");
    }
    if(!p.parts.count("LOC3")&&!p.parts.count("GPS3")&&!p.parts.count("TLT3")) p.survey=std::move(survey);
    p.parts.emplace(m.type,m.attributes);
    if(!p.parts.count("LOC3")||(!p.parts.count("GPS3")&&!p.parts.count("TLT3"))) return true;
    Record r{k,{},p.parts.count("TLT3")!=0};
    for(const auto &[type,a]:p.parts) r.attributes.insert(a.begin(),a.end());
    const auto id=eventIdentity(r);
    const auto receipt=p.utc;
    const auto first=p.first;
    const auto loc=p.parts.at("LOC3");
    auto eventSurvey=std::move(p.survey);
    pending.erase(k);
    if(!seen.emplace(id,loc).second) return true;
    pairedKeys.insert(k);
    if(complete.size()>=1024) throw std::runtime_error("completed event capacity");
    const auto pos=std::upper_bound(complete.begin(),complete.end(),first,[](auto time,const LineEvent &e){return time<e.first;});
    complete.insert(pos,{std::move(r),id,receipt,first,now,std::move(eventSurvey)});
    return true;
  }
  std::vector<LineEvent> takeReady(Clock::time_point now,bool finish=false) {
    std::vector<LineEvent> out;
    while(!complete.empty()&&(finish||now-complete.front().paired>=settle)) {
      // Never extend across an earlier missing measurement. Stop can discard
      // incomplete and later pending events, with an explicit warning.
      bool blocked=false;
      for(const auto &[key,p]:pending) if(p.first<=complete.front().first) {blocked=true;break;}
      if(blocked) break;
      out.push_back(std::move(complete.front()));
      complete.pop_front();
    }
    return out;
  }
};

struct VerticalEstimate {
  double ground;
  std::optional<double> utility;
  bool unknownDepth;
  std::optional<double> geometryElevation() const {
    return unknownDepth?std::optional<double>(ground):utility;
  }
};
inline VerticalEstimate estimateElevation(double gpsAltitude,double antennaOffset,std::optional<double> depth) {
  if(!std::isfinite(gpsAltitude)||!std::isfinite(antennaOffset)||antennaOffset<0||antennaOffset>20)
    throw std::invalid_argument("Invalid verified altitude or antenna offset");
  const double ground=gpsAltitude-antennaOffset;
  if(!std::isfinite(ground)) throw std::invalid_argument("Invalid ground elevation");
  // Keep zero or missing depths in the line using a ground-elevation
  // placeholder. Never claim an estimated buried utility elevation for them.
  if(!depth||*depth==0.0) return {ground,std::nullopt,true};
  if(!std::isfinite(*depth)||*depth<0||*depth>30) return {ground,std::nullopt,false};
  return {ground,ground-*depth,false};
}
}
