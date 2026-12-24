// SPDX-License-Identifier: MIT
// Offline replay uses exactly the same detector as the ROS2 observer.
#include "core/slam/dynamic_detection/dynamic_detector.h"
#include <Eigen/Geometry>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>

namespace fs=std::filesystem;
namespace dd=legkilo::dynamic_detection;
using Poses=std::vector<Eigen::Isometry3d,Eigen::aligned_allocator<Eigen::Isometry3d>>;
namespace {
Poses readPoses(const fs::path& path) {
    std::ifstream in(path); if(!in) throw std::runtime_error("cannot open " + path.string());
    Poses poses; std::string line;
    while(std::getline(in,line)) {
        if(line.find_first_not_of(" \t\r")==std::string::npos) continue;
        std::istringstream ss(line); Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();
        for(int i=0;i<3;++i) for(int j=0;j<4;++j) if(!(ss>>pose.matrix()(i,j))) throw std::runtime_error("expected KITTI poses: 12 numbers per row");
        std::string trailing; if(ss>>trailing) throw std::runtime_error("expected KITTI poses: exactly 12 numbers per row");
        if(!pose.matrix().allFinite() || !((pose.linear().transpose()*pose.linear()).isApprox(Eigen::Matrix3d::Identity(),1e-3)) || std::abs(pose.linear().determinant()-1)>1e-3) throw std::runtime_error("invalid rigid pose");
        poses.push_back(pose);
    }
    return poses;
}
dd::Points load(const fs::path& path,const Eigen::Isometry3d& pose) {
    dd::Points pts;
    if(path.extension()==".pcd") {
        pcl::PointCloud<pcl::PointXYZ> cloud;
        if(pcl::io::loadPCDFile(path.string(),cloud)<0) throw std::runtime_error("cannot read "+path.string());
        pts.reserve(cloud.size()); for(const auto& p:cloud) pts.emplace_back(pose*Eigen::Vector3d(p.x,p.y,p.z));
    } else {
        std::ifstream in(path,std::ios::binary|std::ios::ate);
        if(!in || in.tellg()<0 || in.tellg()%static_cast<std::streamoff>(sizeof(float)*4)!=0) throw std::runtime_error("invalid KITTI XYZI BIN");
        pts.reserve(static_cast<std::size_t>(in.tellg())/(sizeof(float)*4)); in.seekg(0);
        float f[4]; while(in.read(reinterpret_cast<char*>(f),sizeof(f))) pts.emplace_back(pose*Eigen::Vector3d(f[0],f[1],f[2]));
    }
    return pts;
}
void save(const fs::path& path,const pcl::PointCloud<pcl::PointXYZ>& cloud) {
    if (cloud.empty()) { std::ofstream f(path); f<<"# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 0\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 0\nDATA ascii\n"; if(!f) throw std::runtime_error("cannot save empty PCD"); }
    else if(pcl::io::savePCDFileBinary(path.string(),cloud)<0) throw std::runtime_error("cannot save "+path.string());
}
void usage(){std::cout<<"dynamic_detection_replay --session DIR --output NEW_DIR [--start N --end N --accumulate N --support coarse|observed --min-free-hits N --window N --coarse M --fine M --labels LABEL_DIR]\nSession has Scans/ (PCD or KITTI XYZI BIN) and optimized_poses.txt (KITTI world-from-sensor, Z-up). --end exclusive. Labels optional SemanticKITTI moving IDs 252..259.\n";}
}
int main(int argc,char** argv){
    try {
        if(argc==1 || std::string(argv[1])=="--help"){usage();return 0;}
        std::map<std::string,std::string> a;
        for(int i=1;i<argc;i+=2) {if(i+1==argc) throw std::invalid_argument("missing option value"); if(!a.emplace(argv[i],argv[i+1]).second) throw std::invalid_argument("duplicate option");}
        for(const auto& [k,v]:a) if(k!="--session" && k!="--output" && k!="--start" && k!="--end" && k!="--accumulate" && k!="--support" && k!="--min-free-hits" && k!="--window" && k!="--coarse" && k!="--fine" && k!="--labels") throw std::invalid_argument("unknown option "+k);
        if(!a.count("--session")||!a.count("--output")) throw std::invalid_argument("session and output required");
        const fs::path session=a.at("--session"),out=a.at("--output");
        auto get=[&](const char* k,const char* def){return a.count(k)?a.at(k):std::string(def);};
        const auto poses=readPoses(session/"optimized_poses.txt"); std::vector<fs::path> paths;
        for(const auto& e:fs::directory_iterator(session/"Scans")) if(e.is_regular_file()&&(e.path().extension()==".pcd"||e.path().extension()==".bin")) paths.push_back(e.path());
        std::sort(paths.begin(),paths.end());
        if(paths.empty()||paths.size()!=poses.size()) throw std::runtime_error("scan and pose counts must match");
        const int begin=std::stoi(get("--start","0")),end=std::stoi(get("--end",std::to_string(paths.size()).c_str())),acc=std::stoi(get("--accumulate","5"));
        if(begin<0||end<=begin||static_cast<std::size_t>(end)>paths.size()||acc<1||acc>100) throw std::invalid_argument("invalid scan range/accumulation");
        dd::Config c; c.min_free_hits=std::stoi(get("--min-free-hits","2")); c.history_size=std::stoi(get("--window","10")); c.coarse_size=std::stod(get("--coarse","2")); c.fine_size=std::stod(get("--fine","0.2"));
        const auto support=get("--support","observed"); if(support=="observed") c.support=dd::GroundSupport::Observed; else if(support=="coarse") c.support=dd::GroundSupport::Coarse; else throw std::invalid_argument("support must be coarse or observed");
        dd::Detector detector(c);
        if(!fs::create_directory(out)) throw std::runtime_error("output directory exists or cannot create");
        std::ofstream csv(out/"frames.csv"); if(!csv) throw std::runtime_error("cannot open frames.csv"); csv<<"start,end,points,ground,candidates,dynamic,free_columns,prior_frames,processing_ms\n";
        std::ofstream config(out/"config.txt"); config<<"session="<<session<<"\nstart="<<begin<<"\nend="<<end<<"\naccumulate="<<acc<<"\nsupport="<<support<<"\nmin_free_hits="<<c.min_free_hits<<"\nwindow="<<c.history_size<<"\ncoarse="<<c.coarse_size<<"\nfine="<<c.fine_size<<'\n';
        std::size_t total=0,flagged=0,frames=0,tp=0,tn=0,fp=0,fn=0; double elapsed=0;
        pcl::PointCloud<pcl::PointXYZ> raw_map,retained_map,dynamic_map;
        for(int first=begin;first<end;first+=acc){
            const int last=std::min(end,first+acc); dd::Points points; std::vector<std::uint32_t> labels;
            for(int i=first;i<last;++i){
                auto scan=load(paths[i],poses[i]);
                if(a.count("--labels")) {
                    std::ifstream f(fs::path(a.at("--labels"))/(paths[i].stem().string()+".label"),std::ios::binary|std::ios::ate);
                    if(!f||f.tellg()!=static_cast<std::streamoff>(scan.size()*sizeof(std::uint32_t))) throw std::runtime_error("missing/mismatched label file");
                    f.seekg(0); const auto n=labels.size(); labels.resize(n+scan.size()); if(!f.read(reinterpret_cast<char*>(labels.data()+n),scan.size()*sizeof(std::uint32_t))) throw std::runtime_error("label IO error");
                }
                points.insert(points.end(),scan.begin(),scan.end());
            }
            auto r=detector.process(points); const auto& s=r.stats;
            total+=s.valid; flagged+=s.dynamic; elapsed+=s.processing_ms; ++frames;
            csv<<first<<','<<last<<','<<s.valid<<','<<s.ground<<','<<s.candidates<<','<<s.dynamic<<','<<s.free_columns<<','<<s.previous_keyframes<<','<<s.processing_ms<<'\n';
            for(std::size_t j=0;j<points.size();++j){
                if(r.labels[j]==dd::Label::Invalid) continue;
                const auto& v=points[j]; pcl::PointXYZ p(v.x(),v.y(),v.z()); bool d=r.labels[j]==dd::Label::Dynamic;
                raw_map.push_back(p); if(d) dynamic_map.push_back(p); else retained_map.push_back(p);
                if(!labels.empty()){auto sem=labels[j]&0xffffu; if(sem<=1) continue; const bool actual=sem>=252&&sem<=259; if(actual&&d) ++tp; else if(actual) ++fn; else if(d) ++fp; else ++tn;}
            }
            std::cout<<"KF "<<frames-1<<" ["<<first<<","<<last<<") "<<s.dynamic<<"/"<<s.valid<<" dynamic, "<<s.processing_ms<<" ms\n";
        }
        save(out/"raw_map.pcd",raw_map); save(out/"retained_map.pcd",retained_map); save(out/"dynamic_map.pcd",dynamic_map);
        std::ofstream result(out/"summary.json"); result<<std::setprecision(12)<<"{\n  \"keyframes\": "<<frames<<",\n  \"points\": "<<total<<",\n  \"dynamic\": "<<flagged<<",\n  \"mean_processing_ms\": "<<(frames?elapsed/frames:0);
        if(a.count("--labels")){result<<",\n  \"tp\": "<<tp<<",\n  \"tn\": "<<tn<<",\n  \"fp\": "<<fp<<",\n  \"fn\": "<<fn; if(tp+fn) result<<",\n  \"dynamic_recall\": "<<double(tp)/(tp+fn); if(tn+fp) result<<",\n  \"static_preservation\": "<<double(tn)/(tn+fp); if(2*tp+fp+fn) result<<",\n  \"f1\": "<<2.0*tp/(2*tp+fp+fn);}
        result<<"\n}\n"; if(!result||!csv) throw std::runtime_error("IO error writing result");
        std::cout<<"Complete: "<<flagged<<"/"<<total<<" dynamic, "<<elapsed/frames<<" ms/keyframe\n"; return 0;
    }catch(const std::exception& e){std::cerr<<"Error: "<<e.what()<<'\n';return 1;}
}
