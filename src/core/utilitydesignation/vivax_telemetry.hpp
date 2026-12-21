#pragma once
#include <string>
#include <vector>
#include <utility>
#include <cctype>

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
// Only recognized designation-event packets are optionally archived in Test 06.
inline bool shouldArchiveEvent(const PacketType &p,bool captureEnabled,bool rawArchiveEnabled) {
  return captureEnabled && rawArchiveEnabled && p.category=="designation";
}
}
