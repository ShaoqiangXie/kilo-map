// SPDX-License-Identifier: MIT
#include "core/slam/dynamic_detection/dynamic_detector.h"
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace legkilo::dynamic_detection;
void require(bool value,const char* why) { if(!value) throw std::runtime_error(why); }
Points floorPoints() {
    Points p;
    for(int x=-30;x<30;++x) for(int y=-30;y<30;++y) p.emplace_back(x*.1,y*.1,0.0);
    return p;
}
Points withObject(Points p) { p.emplace_back(.41,.41,.8); p.emplace_back(.43,.42,.81); p.emplace_back(.44,.41,.82); return p; }
int main(){
    try {
        const auto floor=floorPoints(); const auto obj=withObject(floor);
        Detector d;
        auto first=d.process(obj); require(first.stats.dynamic==0,"first frame must have no future/current evidence");
        auto second=d.process(obj); require(second.stats.dynamic==0,"persistent occupied voxel falsely dynamic");
        d.reset(); require(d.historySize()==0,"reset did not clear history");
        auto ground=d.process(floor); require(ground.stats.ground==floor.size(),"flat ground extraction failure");
        auto dynamic=d.process(obj); require(dynamic.stats.dynamic==3,"historically free voxel must be dynamic");
        require(dynamic.labels.back()==Label::Dynamic && dynamic.free_hits.back()==1 && dynamic.occupied_hits.back()==0,"dynamic result/evidence mismatch");
        require(dynamic.probability.back()>.5f,"dynamic probability incorrect");
        require(dynamic.stats.ground==floor.size(),"ground must not be removed");
        Config two; two.min_free_hits=2; Detector strict(two); strict.process(floor); require(strict.process(obj).stats.dynamic==0,"min_free_hits ignored");
        Config hist; hist.history_size=2; Detector w(hist); for(int i=0;i<5;++i) w.process(floor); require(w.historySize()==2,"history unbounded");
        Detector unknown; Points far; for(const auto& p:floor) far.emplace_back(p+Eigen::Vector3d(100,100,0)); unknown.process(far); auto u=unknown.process(obj); require(u.stats.dynamic==0 && u.free_hits.back()==0,"unknown treated as free");
        Detector balanced; balanced.process(obj); balanced.process(floor); auto b=balanced.process(obj); require(b.labels.back()==Label::Candidate && b.occupied_hits.back()==1 && b.free_hits.back()==1,"equal opposing evidence should be neutral");
        Detector observed(Config{}); Points shifted; for(const auto& p:floor) shifted.emplace_back(p-Eigen::Vector3d(10,10,0)); observed.process(shifted); Points shobj=shifted; for(std::size_t i=floor.size();i<obj.size();++i) shobj.emplace_back(obj[i]-Eigen::Vector3d(10,10,0)); require(observed.process(shobj).stats.dynamic==3,"negative voxel indexing failed");
        Points bad={Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(),0,0)}; require(observed.process(bad).labels[0]==Label::Invalid,"invalid point not marked");
        require(observed.historySize()==2,"invalid scan modified history");
        Config invalid; invalid.fine_size=0; bool rejected=false; try { Detector nope(invalid); } catch(const std::invalid_argument&){rejected=true;} require(rejected,"invalid config accepted");
        std::cout<<"PASS: ground PCA, temporal free/occupied/unknown, minimum evidence, negative coordinates, bounded history, reset, invalid input/config.\n";
        return 0;
    } catch(const std::exception& e){std::cerr<<"FAIL: "<<e.what()<<'\n'; return 1;}
}
