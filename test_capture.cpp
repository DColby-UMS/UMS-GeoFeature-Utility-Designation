#include "vivax_capture.hpp"
#include <cassert>
#include <iostream>

int main()
{
    using namespace vivax;

    auto now=Clock::now();
    auto later=now+std::chrono::seconds(2);

    auto loc=parse("LOG,LOC3,1,22601150031,8192,1.23,0.123,2,3,0,12,0.01,0.123,1.23,12.34");

    auto gps=parse("LOG,GPS3,1,22601150031,123456.12,010220,5057.5357345,N,00352.4856245,W,4,12,0.91,0.49,0.77,71.95,50.10,0.01,0.01,0.01");

    auto tilt=parse("LOG,TLT3,1,22601150031,123456.12,010220,5057.5357345,N,00352.4856245,W,4,12,0.91,0.49,0.77,71.95,50.10,0.01,0.01,0.01");

    auto marker=parse("LOG,ML_DEPTH1,1,22601150031,2,100,1250");

    Correlator c;

    // Standard designation with 45 attributes
    c.ingest(gps,now);
    c.ingest(loc,now);
    assert(c.ready(now).empty());

    c.ingest(tilt,now);
    assert(c.ready(now).empty());

    auto r=c.ready(later);
    assert(r.size()==1);
    assert(r[0].attributes.size()==45);
    assert(r[0].attributes.count("marker_type")==0);

    // Designation with Marker Type
    c.ingest(marker,now);
    r=c.ready(now);

    assert(r.size()==1);
    assert(r[0].attributes.size()==46);
    assert(std::get<std::int64_t>(
        r[0].attributes.at("marker_type"))==2);

    assert(r[0].attributes.count("marker_scaled_signal")==0);
    assert(r[0].attributes.count("marker_depth_mm")==0);

    // Coordinate conversion
    auto p=position(r[0].attributes,"tilt_");

    assert(std::abs(p.lon+3.874760408333)<1e-9);
    assert(std::abs(p.lat-50.958928908333)<1e-9);

    // Retry and duplicate suppression
    assert(c.ready(now).size()==1);
    c.acknowledge(r[0].key);
    c.ingest(loc,now);
    assert(c.ready(now).empty());

    // Capture without optional messages
    c.reset();
    c.ingest(loc,now);
    c.ingest(gps,now);

    assert(c.ready(later).size()==1);
    assert(c.ready(later)[0].attributes.size()==29);

    // Marker with a different log number
    c.ingest(parse("LOG,ML_DEPTH1,2,22601150031,3,100,1250"),now);

    assert(c.ready(later).size()==1);
    assert(c.ready(later)[0].attributes.count("marker_type")==0);

    // Invalid Marker Type
    bool bad=false;

    try {
        parse("LOG,ML_DEPTH1,1,22601150031,8,100,1250");
    }
    catch(...) {
        bad=true;
    }

    assert(bad);

    // Incomplete record expiration
    c.reset();
    c.ingest(loc,now);

    assert(c.expire(now+std::chrono::seconds(31)).size()==1);

    // Invalid coordinate
    bad=false;

    try {
        degrees(1260,"N",true);
    }
    catch(...) {
        bad=true;
    }

    assert(bad);

    std::cout
        <<"All designation protocol and Marker Type tests passed\n";

    return 0;
}
