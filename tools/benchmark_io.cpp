#include "lidar_viewer/data_io.hpp"
#include <algorithm>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <vector>

// Warm filesystem-cache timing of the same loader used by Studio on every OS.
int main(int argc,char ** argv) {
  try {
    if(argc<2 || argc>3) throw std::runtime_error("Usage: lidar_studio_io_benchmark CLOUD [ITERATIONS]");
    const auto frames=ResolveInputFrames(fs::u8path(argv[1]));
    if(frames.empty()) throw std::runtime_error("No point clouds found");
    const int iterations=argc==3 ? std::stoi(argv[2]) : 30;
    if(iterations<1 || iterations>10000) throw std::runtime_error("Iterations must be 1..10000");
    std::size_t points=0;std::vector<double> times;
    for(int i=-3;i<iterations;++i) {
      const auto started=std::chrono::steady_clock::now();
      const auto frame=LoadFrame(frames.front());points=frame.points.size();
      const auto ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
      if(i>=0) times.push_back(ms);
    }
    std::sort(times.begin(),times.end());
    std::cout<<"{\"points\":"<<points<<",\"iterations\":"<<iterations<<",\"p50_ms\":"<<times[times.size()/2]
      <<",\"p95_ms\":"<<times[std::min(times.size()-1,static_cast<std::size_t>(times.size()*.95))]<<"}\n";
    return 0;
  } catch(const std::exception & error) {std::cerr<<error.what()<<'\n';return 1;}
}
