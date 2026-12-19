#include <mujoco/mujoco.h>
#include "../src/static_lidar.h"

#include <cstdio>
#include <iostream>
#include <cmath>
#include <string_view>

int main(int argc, char **argv)
{
    if (argc != 2) return 2;
    char error[1024]{};
    mjModel *model = mj_loadXML(argv[1], nullptr, error, sizeof(error));
    if (!model) {
        std::cerr << error << '\n';
        return 1;
    }
    mjData *data = mj_makeData(model);
    const int left = mj_name2id(model, mjOBJ_ACTUATOR, "wheel_left");
    const int right = mj_name2id(model, mjOBJ_ACTUATOR, "wheel_right");
    const int accel = mj_name2id(model, mjOBJ_SENSOR, "accelerometer");
    const int gyro = mj_name2id(model, mjOBJ_SENSOR, "gyro");
    if (!data || left < 0 || right < 0 || accel < 0 || gyro < 0) return 1;
    if (std::string_view(argv[1]).ends_with("threerooms-piso-living-mujoco.xml")) {
        mj_forward(model, data);
        bool clearance=true;
        for (int i=0;i<3;++i) {
            std::string name="DOOR_"+std::to_string(i);
            int j=mj_name2id(model,mjOBJ_JOINT,(name+"_hinge").c_str());
            int leaf=mj_name2id(model,mjOBJ_GEOM,(name+"_leaf").c_str());
            if (j<0 || leaf<0) return 1;
            auto& angle=data->qpos[model->jnt_qposadr[j]];
            double initial=angle;
            for (int deg=0;deg<=90;++deg) {
                angle=-deg*M_PI/180;
                mj_forward(model,data);
                for (int c=0;c<data->ncon;++c) {
                    auto& contact=data->contact[c];
                    int body=model->geom_bodyid[leaf];
                    if (model->geom_bodyid[contact.geom1]!=body && model->geom_bodyid[contact.geom2]!=body) continue;
                    int other=model->geom_bodyid[contact.geom1]==body ? contact.geom2 : contact.geom1;
                    std::cout << name << " contacts geom " << other << " at " << deg << " deg\n";
                    clearance=false;
                }
            }
            angle=initial;
        }
        if (!clearance) return 1;
        for (int k=0;k<500;++k) mj_step(model,data);
        for (int j=0;j<model->njnt;++j) {
            const char* name=mj_id2name(model,mjOBJ_JOINT,j);
            if (!name || !std::string_view(name).ends_with("_hinge")) continue;
            int q=model->jnt_qposadr[j];
            if (std::abs(data->qpos[q]-model->qpos0[q])>0.001) return 1;
        }
        mj_resetData(model,data);
        mj_forward(model,data);
        const int site = mj_name2id(model, mjOBJ_SITE, "helios");
        const int robot = mj_name2id(model, mjOBJ_BODY, "shadow");
        if (site < 0 || robot < 0) return 1;
        for (int i=0; i<model->ngeom; ++i)
            if (model->geom_type[i] == mjGEOM_MESH ||
                (model->geom_group[i]==2 && !model->geom_contype[i] && !model->geom_conaffinity[i]))
                model->geom_group[i] = 5;
        const mjtByte groups[mjNGROUP] = {1,1,1,1,1,0};
        int hits = 0;
        for (int i=0; i<360; ++i) {
            double a = i * 3.141592653589793 / 180;
            mjtNum direction[] = {std::cos(a), std::sin(a), 0};
            int geom = -1;
            double d = mj_ray(model,data,data->site_xpos+3*site,direction,groups,1,robot,&geom);
            if (d > 0 && d < 16) ++hits;
            if (i%90 == 0) std::cout << i << " deg: " << d << " m\n";
        }
        std::cout << hits << "/360 horizontal rays hit\n";
        if (hits < 320) return 1;
        shadow_dds::StaticLidar scene;
        std::vector<int> primitives;
        for (int i=0; i<model->ngeom; ++i) {
            if (model->geom_group[i]==5) continue;
            int b=model->geom_bodyid[i];
            while (b && b!=robot) b=model->body_parentid[b];
            if (b==robot) model->geom_group[i]=5;
            else if (model->geom_bodyid[i]!=0 || model->geom_type[i]==mjGEOM_CYLINDER)
                primitives.push_back(i);
            else if (model->geom_type[i]==mjGEOM_BOX)
                scene.box(data->geom_xpos+3*i,data->geom_xmat+9*i,model->geom_size+3*i);
        }
        scene.commit();
        for (bool shut:{false,true}) {
        for (int i=0; i<3; ++i) {
            std::string name="DOOR_"+std::to_string(i)+"_hinge";
            int j=mj_name2id(model,mjOBJ_JOINT,name.c_str());
            if (j<0) return 1;
            if (shut) data->qpos[model->jnt_qposadr[j]]=0;
        }
        mj_forward(model,data);
        auto objects=shadow_dds::snapshot_primitives(model,data,primitives);
        std::cout << (shut?"Closed":"Initial") << " doors, " << objects.size() << " primitives\n";
        for (bool upper : {true,false}) {
            int id=mj_name2id(model,mjOBJ_SITE,upper?"helios":"bpearl");
            if (id<0) return 1;
            auto* p=data->site_xpos+3*id;
            std::array<float,3> origin;
            std::copy_n(p,3,origin.begin());
            int bad=0, total=0;
            double worst=0;
            for (int j=0; j<32; ++j) {
                double el=(upper ? 55.-(j+18)*110./49. : 90.-j*180./63.)*M_PI/180;
                for (int i=0; i<900; ++i) {
                    double h=-i*2*M_PI/900;
                    double local[]={sin(h)*cos(el),-cos(h)*cos(el),sin(el)}, d[3];
                    mju_mulMatVec(d,data->site_xmat+9*id,local,3,3);
                    int g=-1;
                    double ref=mj_ray(model,data,p,d,groups,1,robot,&g);
                    float fast=shadow_dds::scan_range(scene,objects,origin,{float(d[0]),float(d[1]),float(d[2])},100);
                    ++total;
                    if (ref<0 || ref>100) { bad+=std::isfinite(fast); continue; }
                    worst=std::max(worst,std::abs(ref-fast));
                    bad+=std::abs(ref-fast)>0.001;
                }
            }
            std::cout << (upper?"Helios":"Bpearl") << " mismatches over 1mm: " << bad
                      << "/" << total << " max error (m) " << worst << '\n';
            if (bad) return 1;
        }
        }
    }
    bool ok = true;
    for (bool pivot : {false,true}) {
        mj_resetData(model,data);
        const double x=data->qpos[0], y=data->qpos[1];
        for (int k=0;k<250;++k) {
            double speed=std::min(1.0,0.04*(k+1));
            data->ctrl[left] = pivot ? -speed : speed;
            data->ctrl[right] = speed;
            mj_step(model,data);
        }
        double dx=data->qpos[0]-x, dy=data->qpos[1]-y;
        double yaw=2*std::atan2(data->qpos[6],data->qpos[3]);
        double wz=data->sensordata[model->sensor_adr[gyro]+2];
        std::cout << (pivot?"pivot":"forward") << " dx=" << dx << " dy=" << dy
                  << " yaw=" << yaw << " gyro=" << wz << '\n';
        ok &= pivot ? std::hypot(dx,dy)<0.02 && std::abs(yaw-0.735)<0.12 && std::abs(wz-0.386)<0.07
                    : std::abs(dx)<0.02 && std::abs(dy-0.19)<0.03 && std::abs(yaw)<0.02;
    }
    mj_deleteData(data);
    mj_deleteModel(model);
    return !ok;
}
