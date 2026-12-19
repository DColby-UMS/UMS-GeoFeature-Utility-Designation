#pragma once
#include "vivax_parser.hpp"
#include <chrono>
#include <set>
#include <optional>
namespace vivax {
using Clock=std::chrono::steady_clock;
using Key=std::pair<std::string,std::int64_t>;
struct Position {double lon,lat,alt;};
inline double degrees(double raw,const std::string& hemi,bool latitude){
 double d=std::floor(raw/100), m=raw-d*100, limit=latitude?90:180;
 if(raw<0||m>=60||d>limit||(d==limit&&m>0)|| (latitude?(hemi!="N"&&hemi!="S"):(hemi!="E"&&hemi!="W"))) throw std::invalid_argument("coordinate");
 return (d+m/60)*((hemi=="S"||hemi=="W")?-1:1);
}
inline Position position(const Attributes& a,const std::string& p){
 auto n=[&](const std::string& s){return std::get<double>(a.at(p+s));};
 auto t=[&](const std::string& s){return std::get<std::string>(a.at(p+s));};
 const auto fix=std::get<std::int64_t>(a.at(p+"fix"));
 if(fix<1||fix>5) throw std::invalid_argument("A valid measured GPS fix (1-5) is required; RTK fixed is optional");
 return {degrees(n("longitude"),t("lon_hemi"),false),degrees(n("latitude"),t("lat_hemi"),true),n("altitude_m")};
}
struct Record {Key key; Attributes attributes; bool hasTilt;};
class Correlator {
 struct Pending {std::map<std::string,Attributes> parts; Clock::time_point first;};
 std::map<Key,Pending> pending; std::set<Key> delivered;
 public:
 void reset(){pending.clear();delivered.clear();}
 void ingest(const Message& m,Clock::time_point now){
 Key k{std::get<std::string>(m.attributes.at("designator_serial")),std::get<std::int64_t>(m.attributes.at("log_number"))};
 if(delivered.count(k))return;
 if(!pending.count(k)&&pending.size()>=1024)throw std::runtime_error("pending capacity");
 auto& p=pending.try_emplace(k,Pending{{},now}).first->second;
 auto it=p.parts.find(m.type); if(it!=p.parts.end()&&it->second!=m.attributes)throw std::runtime_error("conflicting duplicate message");
 p.parts.emplace(m.type,m.attributes);
 }
 // Caller must acknowledge only after durable feature save; incomplete records remain available for reporting until expired.
 std::vector<Record> ready(Clock::time_point now,
     std::chrono::milliseconds wait=std::chrono::milliseconds(1500)) const {
   std::vector<Record> out;

   for(const auto& [k,p]:pending){
     if(!p.parts.count("LOC3") || !p.parts.count("GPS3"))
       continue;

     bool tilt=p.parts.count("TLT3");
     bool marker=p.parts.count("ML_DEPTH1");

     if((!tilt || !marker) && now-p.first<wait)
       continue;

     Record r{k,{},tilt};

     for(const auto& [type,a]:p.parts){
       for(const auto& [name,value]:a){
         if(name=="marker_scaled_signal" || name=="marker_depth_mm")
           continue;

         r.attributes.emplace(name,value);
       }
     }

     out.push_back(std::move(r));
   }

   return out;
 }
 void acknowledge(const Key& k){delivered.insert(k);pending.erase(k);}
 std::vector<Key> expire(Clock::time_point now,std::chrono::seconds age=std::chrono::seconds(30)){std::vector<Key> out;for(auto i=pending.begin();i!=pending.end();){if(now-i->second.first>=age){out.push_back(i->first);i=pending.erase(i);}else ++i;}return out;}
};
}
