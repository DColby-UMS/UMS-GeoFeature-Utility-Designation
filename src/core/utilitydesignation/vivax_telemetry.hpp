#pragma once
#include <string>
#include <vector>
#include <utility>
#include <cctype>
#include <chrono>
#include <deque>
#include <optional>

namespace vivax {
inline std::string trimToken(const std::string &s) {
  const auto a=s.find_first_not_of(" \t\r\n");
  if(a==std::string::npos) return {};
  return s.substr(a,s.find_last_not_of(" \t\r\n")-a+1);
}
// Keep empty fields, including a trailing comma. Raw data is retained separately.
inline std::vector<std::string> telemetryTokens(const std::string &s) {
  std::vector<std::string> out;
  std::size_t start=0;
  for(;;) {
    const auto end=s.find(',',start);
    out.push_back(trimToken(s.substr(start,end==std::string::npos?end:end-start)));
    if(end==std::string::npos) return out;
    start=end+1;
  }
}
struct Frame {
  std::string bytes;
  bool complete;
};
// Preserve exact incoming bytes, even when fragmented, malformed or oversized.
// Oversized lines are split into non-parseable fragments, never into apparent events.
class ArchiveFramer {
  std::string buffer;
  bool oversized=false;
  static constexpr std::size_t limit=65536;
public:
  std::vector<Frame> feed(const std::string &bytes) {
    std::vector<Frame> out;
    for(char c:bytes) {
      buffer+=c;
      if(c=='\n') {
        out.push_back({std::move(buffer),!oversized});
        buffer.clear(); oversized=false;
      } else if(buffer.size()>=limit) {
        out.push_back({std::move(buffer),false});
        buffer.clear(); oversized=true;
      }
    }
    return out;
  }
  // Discard a frame that straddles the capture ON/OFF boundary.
  void discardPartial() {
    if(!buffer.empty()) { buffer.clear(); oversized=true; }
  }
  std::vector<Frame> finish() {
    std::vector<Frame> out;
    if(!buffer.empty()) out.push_back({std::move(buffer),false});
    buffer.clear(); oversized=false;
    return out;
  }
};
struct PacketType {
  std::string type, category;
};
inline PacketType classify(const std::string &line, bool complete=true) {
  if(!complete) return {"FRAGMENT","unknown"};
  const auto t=telemetryTokens(line);
  if(t[0].size() && t[0][0]=='$') return {t[0].substr(1),"nmea"};
  if(t[0]=="LOG" && t.size()>1) {
    if(t[1]=="GUIDE") return {"GUIDE","guidance"};
    if(t[1]=="LOC3"||t[1]=="GPS3"||t[1]=="TLT3"||t[1]=="ML_DEPTH1") return {t[1],"designation"};
    return {t[1],"other_obp"};
  }
  if(t[0]=="GUIDE") return {"GUIDE","guidance"};
  return {"UNKNOWN","unknown"};
}
inline bool background(const PacketType &p) { return p.category=="nmea"||p.category=="guidance"; }
inline bool archivePacket(const PacketType &p,bool continuous) { return continuous||!background(p); }
// Recognize documented button-log families even when their payload is not
// understood by the Format 3 point parser. Unknown messages are context only.
inline bool isEventAnchor(const PacketType &p) {
  if(p.category=="designation") return true;
  if(p.category!="other_obp") return false;
  return p.type=="LOC"||p.type=="LOC1"||p.type=="LOC2"||
         p.type=="GPS"||p.type=="LFFF"||p.type=="LFFF1"||p.type=="ML_DEPTH";
}

// Optional diagnostic archive: keep a bounded rolling pre-event buffer in RAM.
// Only a known log packet releases it; continue preserving all frames for a
// short period after the last known event packet. Overlapping windows share
// rows (no duplicate sequence numbers). Never infer a GPS/marker association
// or create a point from these time-adjacent diagnostic packets.
template<class Row> class EventArchiveWindow {
  using Clock=std::chrono::steady_clock;
  struct Entry { Clock::time_point received; Row row; std::size_t bytes; };
  std::deque<Entry> pending;
  std::size_t pendingBytes=0;
  std::optional<Clock::time_point> until;
  static constexpr auto span=std::chrono::seconds(3);
  static constexpr std::size_t maxFrames=512, maxBytes=2*1024*1024;
  void popOldest() {
    pendingBytes-=pending.front().bytes;
    pending.pop_front();
  }
public:
  struct Output { Row row; bool context; };
  void reset() { pending.clear(); pendingBytes=0; until.reset(); }
  std::vector<Output> ingest(Row row, std::size_t bytes, bool anchor,
                             Clock::time_point now, bool enabled) {
    std::vector<Output> out;
    if(!enabled) { reset(); return out; }
    while(!pending.empty() && now-pending.front().received>span) popOldest();
    if(anchor) {
      while(!pending.empty()) {
        out.push_back({std::move(pending.front().row),true});
        popOldest();
      }
      until=now+span;
      out.push_back({std::move(row),false});
    } else if(until && now<=*until) {
      out.push_back({std::move(row),true});
    } else {
      until.reset();
      if(bytes<=maxBytes) {
        while(!pending.empty() && (pending.size()>=maxFrames || pendingBytes+bytes>maxBytes))
          popOldest();
        pending.push_back({now,std::move(row),bytes});
        pendingBytes+=bytes;
      }
    }
    return out;
  }
};
}
