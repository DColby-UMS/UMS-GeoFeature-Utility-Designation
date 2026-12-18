#pragma once
#include <string>
#include <vector>
#include <map>
#include <variant>
#include <cstdint>
#include <cmath>
#include <stdexcept>
#include <sstream>
#include <regex>
namespace vivax {
using Value=std::variant<std::int64_t,double,std::string>;
using Attributes=std::map<std::string,Value>;
struct Message { std::string type; Attributes attributes; };
struct Field { const char* name; const char* type; };
inline const std::map<std::string,std::vector<Field>> schema={
{"ML_DEPTH1",{{"log_number","int64"},{"designator_serial","str:11"},{"marker_type","marker_type"},{"marker_scaled_signal","int"},{"marker_depth_mm","int"}}},
{"LOC3",{{"log_number","int64"},{"designator_serial","str:11"},{"frequency_hz","int"},{"depth_m","float"},{"current_a","float"},{"signal_direction","int"},{"designate_view","int"},{"designate_mode","int"},{"gain_db","int"},{"vector_offset_m","float"},{"vector_separation_m","float"},{"compass_rad","float"},{"distance_m","float"}}},
{"GPS3",{{"log_number","int64"},{"designator_serial","str:11"},{"gps_time","str:9"},{"gps_date","str:6"},{"gps_latitude","float"},{"gps_lat_hemi","str:1"},{"gps_longitude","float"},{"gps_lon_hemi","str:1"},{"gps_fix","int"},{"gps_satellites","int"},{"gps_pdop","float"},{"gps_hdop","float"},{"gps_vdop","float"},{"gps_altitude_m","float"},{"gps_geoid_m","float"},{"gps_sd_lat_m","float"},{"gps_sd_lon_m","float"},{"gps_sd_alt_m","float"}}},
{"TLT3",{{"log_number","int64"},{"designator_serial","str:11"},{"tilt_time","str:9"},{"tilt_date","str:6"},{"tilt_latitude","float"},{"tilt_lat_hemi","str:1"},{"tilt_longitude","float"},{"tilt_lon_hemi","str:1"},{"tilt_fix","int"},{"tilt_satellites","int"},{"tilt_pdop","float"},{"tilt_hdop","float"},{"tilt_vdop","float"},{"tilt_altitude_m","float"},{"tilt_geoid_m","float"},{"tilt_sd_lat_m","float"},{"tilt_sd_lon_m","float"},{"tilt_sd_alt_m","float"}}},
};
inline Message parse(const std::string& line) {
 std::vector<std::string> tokens; std::istringstream in(line); std::string s;
 while(std::getline(in,s,',')){ auto a=s.find_first_not_of(" \t\r"); auto b=s.find_last_not_of(" \t\r"); tokens.push_back(a==std::string::npos?"":s.substr(a,b-a+1)); }
 if(tokens.size()<2 || tokens[0]!="LOG" || !schema.count(tokens[1])) throw std::invalid_argument("unsupported message");
 Message m{tokens[1],{}}; const auto& fs=schema.at(m.type);
 if(tokens.size()!=fs.size()+2) throw std::invalid_argument("field count");
 for(size_t i=0;i<fs.size();++i){ const auto& t=tokens[i+2]; std::string kind=fs[i].type; std::string name=fs[i].name; size_t end=0;
 if(kind.rfind("str:",0)==0){ if(t.empty() || t.size()>std::stoul(kind.substr(4))) throw std::invalid_argument(name); m.attributes[name]=t; }
 else if(kind=="marker_type"){
   if(t.size()!=1 || t[0]<'0' || t[0]>'7')
     throw std::invalid_argument(name);
   m.attributes[name]=std::int64_t(t[0]-'0');
 }
 else if(kind=="float"){ if(!std::regex_match(t,std::regex("[+-]?[0-9]+(\\.[0-9]+)?"))) throw std::invalid_argument(name); double v=std::stod(t,&end); if(end!=t.size()||!std::isfinite(v)) throw std::invalid_argument(name); m.attributes[name]=v; }
 else { if(!std::regex_match(t,std::regex("[0-9]+"))) throw std::invalid_argument(name); auto v=std::stoll(t,&end); if(end!=t.size()||v<0||v>(kind=="int64"?4294967295LL:2147483647LL)||(name=="log_number"&&v==0)) throw std::invalid_argument(name); m.attributes[name]=std::int64_t(v); }
 }
 if(std::get<std::string>(m.attributes.at("designator_serial")).size()!=11) throw std::invalid_argument("serial length");
 return m;
}
// Incremental CRLF framing; caller handles parse errors and GUIDE separately.
class Framer { std::string buffer; bool dropping=false; public:
 std::vector<std::string> feed(const std::string& bytes){ std::vector<std::string> lines; for(char c:bytes){ if(c=='\n'){ if(!dropping&&!buffer.empty()&&buffer.back()=='\r'){buffer.pop_back();lines.push_back(buffer);} buffer.clear();dropping=false; } else if(!dropping){ if(buffer.size()>=1024){buffer.clear();dropping=true;} else buffer+=c; }} return lines; }
};
}
