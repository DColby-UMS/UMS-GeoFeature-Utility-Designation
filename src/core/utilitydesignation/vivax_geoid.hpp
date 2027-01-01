#pragma once
#include <cmath>
#include <array>
#include <optional>
#include <stdexcept>
namespace vivax {
// A geographic GeoTIFF may encode longitudes in [0,360], while the
// receiver emits [-180,180]. Test equivalent meridians only, never clip
// or extrapolate. The inverse affine transform produces pixel corners.
struct RasterCenter { double x,y; };
inline std::optional<RasterCenter> rasterSampleCenter(const double inverse[6],int width,int height,double lon,double lat) {
  if(!std::isfinite(lon)||!std::isfinite(lat)||lat<-90||lat>90||lon<-360||lon>360||width<2||height<2)
    return std::nullopt;
  for(double candidate:std::array<double,3>{lon,lon+360.0,lon-360.0}) {
    const double x=inverse[0]+inverse[1]*candidate+inverse[2]*lat-0.5;
    const double y=inverse[3]+inverse[4]*candidate+inverse[5]*lat-0.5;
    if(std::isfinite(x)&&std::isfinite(y)&&x>=0&&y>=0&&x<width-1&&y<height-1)
      return RasterCenter{x,y};
  }
  return std::nullopt;
}
// GDAL corner-based raster coordinates. Four neighboring *centers*, not
// corners, participate; never extrapolate or interpolate across NoData.
inline double bilinearUndulation(double x,double y,double a,double b,double c,double d) {
  if(!std::isfinite(x)||!std::isfinite(y)||x<0||x>1||y<0||y>1||
     !std::isfinite(a)||!std::isfinite(b)||!std::isfinite(c)||!std::isfinite(d))
    throw std::invalid_argument("Invalid geoid sample");
  const double n=(1-y)*((1-x)*a+x*b)+y*((1-x)*c+x*d);
  if(std::abs(n)>200) throw std::invalid_argument("Geoid undulation outside expected metre range");
  return n;
}
// The signed receiver undulation is N=h-H, in metres. Never guess a
// missing offset or discard its sign. The mode is explicitly user-confirmed.
inline double receiverEllipsoidHeight(double altitude,std::optional<double> reportedUndulation,bool reconstruct) {
  if(!std::isfinite(altitude)) throw std::invalid_argument("Invalid Vivax altitude");
  if(!reconstruct) return altitude;
  if(!reportedUndulation||!std::isfinite(*reportedUndulation)||std::abs(*reportedUndulation)>200)
    throw std::invalid_argument("Valid signed Vivax geoid offset required to reconstruct ellipsoid height");
  const double h=altitude+*reportedUndulation;
  if(!std::isfinite(h)) throw std::invalid_argument("Invalid reconstructed ellipsoid height");
  return h;
}
inline double orthometricHeight(double ellipsoid,double undulation) {
  if(!std::isfinite(ellipsoid)||!std::isfinite(undulation))
    throw std::invalid_argument("Invalid vertical reference");
  return ellipsoid-undulation;
}
inline double metresToFeet(double metres,bool usSurveyFeet) {
  return metres*(usSurveyFeet?3937.0/1200.0:1.0/0.3048);
}
}
