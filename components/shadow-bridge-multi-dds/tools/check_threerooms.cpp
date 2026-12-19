// Read-only domain 7 check. Run with Shadow stationary at the ThreeRooms spawn.
#include "media_transport.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>
#include <algorithm>
#include <cstring>
#include <fstream>
#include <set>
using namespace rc::media;
using namespace std::chrono;

struct Stats {
    int n = 0, bad = 0;
    uint64_t last = 0;
    void sample(uint64_t stamp, bool valid) {
        if (!valid || stamp <= last) ++bad;
        last = stamp;
        ++n;
    }
    bool report(const char* label, int minimum) const {
        std::printf("%s %.1f Hz, %d invalid samples\n", label, n/5., bad);
        return n >= minimum && !bad;
    }
};

struct Cloud : Stats {
    void read(const LidarFrame& f, bool upper) {
        int floor = 0, east = 0, north = 0, below = 0;
        const auto& p = f.points();
        if (f.stride()!=3 || f.count()>p.size()/3) return sample(f.stamp_ms(),false);
        for (unsigned i=0; i<3*f.count(); i+=3) {
            // body <- device: Ry(pi), then translation. Add base clearance.
            double x=-p[i], y=p[i+1], z=(upper?1.075:0.67)+0.033-p[i+2];
            if (!std::isfinite(x+y+z) || z < -0.02) ++below;
            if (std::abs(z)<0.02) ++floor;
            if (std::abs(y)<0.05 && std::abs(x-1.99)<0.04) ++east;
            if (std::abs(x)<0.05 && std::abs(y-2.66)<0.05) ++north;
        }
        if (!n) std::printf("%s points %u floor %d below/invalid %d east %d north %d\n",
                           upper?"Helios":"Bpearl", f.count(),floor,below,east,north);
        sample(f.stamp_ms(), floor>100 && !below && (!upper || (east && north)));
    }
};

int main(int argc, char** argv) {
    const bool save=argc==2 && std::string(argv[1])=="--save";
    MediaSubscriber rgb,depth;
    Image360Subscriber ricoh;
    Stats color,dist,pano;
    std::set<uint64_t> rgb_stamps,depth_stamps,pano_stamps;
    LidarSubscriber h,b;
    ImuSubscriber i;
    OdomSubscriber o;
    SubscriberConfig cfg;
    cfg.domain_id=7;
    cfg.topic_name="rc/zed/rgb";
    if (!rgb.init(cfg)) return 2;
    cfg.topic_name="rc/zed/depth";
    if (!depth.init(cfg)) return 2;
    cfg.topic_name="rc/ricoh/rgb";
    if (!ricoh.init(cfg)) return 2;
    cfg.topic_name="rc/lidar3d/points";
    if (!h.init(cfg)) return 2;
    cfg.topic_name="rc/lidar3d/bpearl";
    if (!b.init(cfg)) return 2;
    cfg.data_sharing=false;
    cfg.history_depth=8;
    cfg.topic_name="rc/imu/data";
    if (!i.init(cfg)) return 2;
    cfg.topic_name="rc/odom/data";
    if (!o.init(cfg)) return 2;
    Cloud helios, pearl;
    Stats imu, odom;
    std::this_thread::sleep_for(seconds(1));
    auto end=steady_clock::now()+seconds(5);
    while (steady_clock::now()<end) {
        auto image=[&](const auto& f,Stats& stats,unsigned w,unsigned height,const char* path) {
            bool valid=f.width()==w && f.height()==height && f.step()==3*w && f.size()==3*w*height;
            if (valid && !stats.n) {
                auto p=f.data().data();
                auto [lo,hi]=std::minmax_element(p,p+f.size());
                valid=(*hi-*lo)>20;
                std::printf("%s range %d..%d\n",path,*lo,*hi);
                if (save) {
                    std::ofstream out(path,std::ios::binary);
                    out<<"P6\n"<<w<<" "<<height<<"\n255\n";
                    out.write(reinterpret_cast<const char*>(p),f.size());
                }
            }
            stats.sample(f.stamp_ms(),valid);
        };
        rgb.poll([&](const auto& f,auto){
            image(f,color,1280,720,"zed.ppm");
            rgb_stamps.insert(f.stamp_ms());
        });
        ricoh.poll([&](const auto& f,auto){
            image(f,pano,1920,960,"ricoh.ppm");
            pano_stamps.insert(f.stamp_ms());
        });
        depth.poll([&](const auto& f,auto){
            bool valid=f.format()==FORMAT_DEPTH_F32 && f.width()==1280 && f.height()==720
                       && f.step()==5120 && f.size()==1280*720*4;
            auto at=[&](int row){
                float d;
                std::memcpy(&d,f.data().data()+4*(row*1280+640),4);
                return d;
            };
            if (!dist.n) std::printf("ZED center %.3f m, bottom center %.3f m\n",at(360),at(719));
            dist.sample(f.stamp_ms(),valid && std::abs(at(360)-2.57)<0.08 && std::abs(at(719)-1.22)<0.08);
            depth_stamps.insert(f.stamp_ms());
        });
        h.poll([&](const auto& f,auto){ helios.read(f,true); });
        b.poll([&](const auto& f,auto){ pearl.read(f,false); });
        i.poll([&](const auto& f,auto){
            if (!imu.n) std::printf("acc_z %.4f gyro_z %.5f yaw %.4f\n",f.acc_z(),f.gyro_z(),f.yaw());
            imu.sample(f.stamp_ms(),std::abs(f.acc_z()-9.81)<0.2 && std::abs(f.gyro_z())<0.05 && std::abs(f.yaw())<0.02);
        });
        o.poll([&](const auto& f,auto){
            if (!odom.n) std::printf("adv %.4f side %.4f rot %.4f period %.2f ms\n",f.adv(),f.side(),f.rot(),f.period_ms());
            odom.sample(f.stamp_ms(), std::hypot(f.adv(),f.side())<0.05 && std::abs(f.rot())<0.1 && std::abs(f.period_ms()-8)<0.01);
        });
        std::this_thread::sleep_for(milliseconds(1));
    }
    bool ok=helios.report("Helios",80);
    ok &= pearl.report("Bpearl",80);
    ok &= imu.report("IMU",400);
    ok &= odom.report("Odom",400);
    ok &= color.report("ZED RGB",120);
    ok &= dist.report("ZED depth",120);
    ok &= pano.report("Ricoh",120);
    int common=0;
    for (auto stamp:rgb_stamps) common+=depth_stamps.contains(stamp) && pano_stamps.contains(stamp);
    std::printf("%d camera triplets with identical capture stamps\n",common);
    ok &= common>=120;
    return !ok;
}
