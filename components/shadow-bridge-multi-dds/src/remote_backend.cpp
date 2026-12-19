#include "remote_backend.h"
#include "static_lidar.h"
#include <ConfigLoader/ConfigLoader.h>
#include <QCryptographicHash>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <cmath>
#include <cstring>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

namespace shadow_dds {
namespace {
constexpr size_t pixels = 1280 * 720, bytes = pixels * 7 + 1920 * 960 * 3;
using V = std::array<float, 3>;
using Scene = std::shared_ptr<const StaticLidar>;
void require(bool ok, const char *why) {
    if (!ok)
        throw std::runtime_error(std::string("Shadow remote backend: ") + why);
}
QByteArray readFile(const QString &path) {
    QFile f(path);
    require(f.open(QIODevice::ReadOnly), "cannot read exported scene");
    return f.readAll();
}
Scene loadMesh(const QString &path) {
    auto buf = readFile(path + ".tri");
    require(!buf.isEmpty() && buf.size() % 36 == 0, "invalid triangle data");
    auto result = std::make_shared<StaticLidar>();
    for (qsizetype i = 0; i < buf.size(); i += 36) {
        std::array<V, 3> tri;
        std::memcpy(&tri, buf.constData() + i, 36);
        result->triangle(tri);
    }
    result->commit();
    return result;
}
struct DoorMesh {
    Scene mesh;
    V pivot;
    double yaw, initial;
};
struct LocalRay {
    Scene mesh;
    V p;
    double c, s;
};
double number(QJsonValue v) {
    require(v.isDouble() && std::isfinite(v.toDouble()), "missing or invalid numeric field");
    return v.toDouble();
}
struct Remote final : SimulatorBackend {
    std::string engine, endpoint;
    QString root;
    int fd = -1;
    const unsigned char *frames = nullptr;
    Scene building;
    std::vector<DoorState> leaves;
    std::vector<DoorMesh> geometry;
    std::array<std::array<float, 12>, 2> mounts{};
    CameraSink sink;
    BaseState base;
    WheelState wheels;
    ImuSample imu;
    ImageFrame zed, ricoh;
    V spawn{};
    double left = 0, right = 0;

    Remote(std::string e, std::string path, std::string dir)
        : engine(std::move(e)), endpoint(std::move(path)), root(QString::fromStdString(dir) + "/") {}
    ~Remote() override { stop(); }
    void stop() override {
        if (frames)
            munmap(const_cast<unsigned char *>(frames), bytes);
        frames = nullptr;
        if (fd >= 0)
            close(fd);
        fd = -1;
    }
    bool initialize(const ConfigLoader &config) override {
        auto data = readFile(root + "scene.json");
        auto spec = QJsonDocument::fromJson(data).object();
        require(spec["version"].toInt() == 1, "unsupported scene version");
        auto graph = readFile(QString::fromStdString(config.get<std::string>("MediaPlane.MountFile")));
        require(spec["graph_hash"].toString().toLatin1() ==
                    QCryptographicHash::hash(graph, QCryptographicHash::Sha256).toHex(),
                "mount graph changed, regenerate the remote scene");
        building = loadMesh(root + "apartment");
        for (auto item : spec["doors"].toArray()) {
            auto d = item.toObject();
            auto id = d["id"].toString();
            require(id.startsWith("DOOR_") && !id.contains('/'), "bad door id");
            auto f = d["frame"].toArray();
            DoorState door;
            door.id = id.toStdString();
            door.pose.position = {number(f.at(0)), number(f.at(1)), 0};
            door.pose.quaternion = {0, 0, sin(number(f.at(2)) / 2), cos(number(f.at(2)) / 2)};
            door.angle = number(d["angle"]);
            leaves.push_back(door);
            auto pivot = d["pivot"].toArray();
            geometry.push_back(
                {loadMesh(root + id),
                 {float(number(pivot.at(0))), float(number(pivot.at(1))), float(number(pivot.at(2)))},
                 number(d["yaw"]),
                 door.angle});
        }
        for (int i = 0; i < 3; i++)
            spawn[i] = number(spec["spawn"].toArray().at(i));
        for (int k = 0; k < 2; k++) {
            auto m = spec["lidars"].toObject()[k ? "bpearl" : "helios"].toArray();
            for (int i = 0; i < 12; i++)
                mounts[k][i] = number(m.at(i / 4).toArray().at(i % 4));
        }
        zed.width = 1280;
        zed.height = 720;
        zed.channels = 3;
        zed.focal_x = zed.focal_y = number(spec["cameras"].toObject()["zed"].toObject()["focal"]);
        ricoh.width = 1920;
        ricoh.height = 960;
        ricoh.channels = 3;
        zed.rgb.resize(3 * pixels);
        zed.depth.resize(pixels);
        ricoh.rgb.resize(1920 * 960 * 3);
        sockaddr_un addr{};
        addr.sun_family = AF_UNIX;
        require(endpoint.size() < sizeof(addr.sun_path), "socket path too long");
        std::strcpy(addr.sun_path, endpoint.c_str());
        fd = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
        require(fd >= 0, "socket failed");
        timeval timeout{10, 0};
        require(!setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) &&
                    !setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout)),
                "socket timeout setup");
        require(!::connect(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)),
                "start the selected adapter first");
        char hello[128]{};
        alignas(cmsghdr) char control[CMSG_SPACE(sizeof(int))]{};
        iovec buf{hello, sizeof(hello)};
        msghdr msg{};
        msg.msg_iov = &buf;
        msg.msg_iovlen = 1;
        msg.msg_control = control;
        msg.msg_controllen = sizeof(control);
        auto n = recvmsg(fd, &msg, MSG_CMSG_CLOEXEC);
        auto h = CMSG_FIRSTHDR(&msg);
        require(n > 0 && h && h->cmsg_level == SOL_SOCKET && h->cmsg_type == SCM_RIGHTS &&
                    h->cmsg_len == CMSG_LEN(sizeof(int)),
                "missing shared camera buffer");
        int mem;
        std::memcpy(&mem, CMSG_DATA(h), sizeof(mem));
        struct stat st{};
        void *mapping = MAP_FAILED;
        if (!fstat(mem, &st) && st.st_size == bytes)
            mapping = mmap(nullptr, bytes, PROT_READ, MAP_SHARED, mem, 0);
        close(mem);
        require(mapping != MAP_FAILED, "bad frame buffer");
        frames = static_cast<unsigned char *>(mapping);
        auto hash = QCryptographicHash::hash(data, QCryptographicHash::Sha256).toHex().toStdString();
        require(std::string(hello, n) == "shadow/1 " + engine + " " + hash, "engine or scene mismatch");
        reset();
        return true;
    }
    QJsonObject call(QJsonObject req) {
        auto data = QJsonDocument(req).toJson(QJsonDocument::Compact);
        char reply[4096];
        require(send(fd, data.constData(), data.size(), MSG_NOSIGNAL) == data.size(), "adapter disconnected");
        auto n = recv(fd, reply, sizeof(reply), MSG_TRUNC);
        require(n > 0 && size_t(n) <= sizeof(reply), "adapter timeout or disconnect");
        auto doc = QJsonDocument::fromJson(QByteArray(reply, n));
        require(doc.isObject(), "invalid reply");
        return doc.object();
    }
    void reset() override {
        call({{"op", "reset"}});
        left = right = 0;
        base = {};
        imu = {};
        imu.acceleration[2] = 9.81;
        std::copy(spawn.begin(), spawn.end(), base.pose.position.begin());
        wheels = {{0., 0.}, {0., 0.}};
        for (size_t i = 0; i < leaves.size(); ++i)
            leaves[i].angle = geometry[i].initial;
    }
    bool step(int ms) override {
        if (ms <= 0 || ms > 100)
            return false;
        auto r = call({{"op", "step"}, {"ms", ms}, {"speed", QJsonArray{left, right}}});
        auto p = r["pose"].toArray(), v = r["velocity"].toArray(), w = r["wheels"].toArray();
        auto yaw = number(p.at(3));
        for (int i = 0; i < 3; i++) {
            base.pose.position[i] = number(p.at(i));
            imu.acceleration[i] = number(r["acceleration"].toArray().at(i));
        }
        base.pose.quaternion = {0, 0, sin(yaw / 2), cos(yaw / 2)};
        base.linear_velocity = {number(v.at(0)), number(v.at(1)), 0};
        imu.angular_velocity = base.angular_velocity = {0, 0, number(v.at(2))};
        imu.rpy[2] = yaw;
        imu.simulation_time = number(r["time"]);
        wheels = {{number(w.at(0)), number(w.at(1))}, {left, right}};
        return true;
    }
    double simulation_time() const override { return imu.simulation_time; }
    BaseState read_base_state() const override { return base; }
    WheelState read_wheels() const override { return wheels; }
    ImuSample read_imu() const override { return imu; }
    void start_cameras(const ConfigLoader &, CameraSink f) override { sink = std::move(f); }
    void capture_cameras(std::int64_t stamp) override {
        if (!sink)
            return;
        call({{"op", "capture"}});
        std::memcpy(zed.rgb.data(), frames, 3 * pixels);
        std::memcpy(zed.depth.data(), frames + 3 * pixels, 4 * pixels);
        std::memcpy(ricoh.rgb.data(), frames + 7 * pixels, ricoh.rgb.size());
        zed.simulation_time = ricoh.simulation_time = simulation_time();
        sink(zed, ricoh, stamp);
    }
    void set_wheel_velocity(double l, double r) override {
        left = l;
        right = r;
    }
    std::vector<DoorState> doors() const override { return leaves; }
    bool set_door_angle(std::string_view id, double a) override {
        if (!std::isfinite(a))
            return false;
        for (size_t i = 0; i < leaves.size(); ++i)
            if (leaves[i].id == id) {
                a = std::clamp(a, -3.14, 0.);
                call({{"op", "door"}, {"index", int(i)}, {"angle", a}});
                leaves[i].angle = a;
                return true;
            }
        return false;
    }
    // The robot is the only movable body here: "shadow" reads the planar drive pose (GT) and teleports it.
    std::optional<ObjectState> object(std::string_view id) const override {
        if (id != "shadow")
            return {};
        return ObjectState{std::string(id), base.pose};
    }
    bool set_object(std::string_view id, const Pose &p) override {
        if (id != "shadow")
            return false;
        const auto &q = p.quaternion;
        const double yaw = std::atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
        if (not std::isfinite(yaw) or not std::isfinite(p.position[0]) or not std::isfinite(p.position[1]))
            return false;
        // z stays the spawn height: the drive is planar, a lifted camera would bias every depth.
        call({{"op", "pose"}, {"pose", QJsonArray{p.position[0], p.position[1], spawn[2], yaw}}});
        base.pose.position = {p.position[0], p.position[1], spawn[2]};
        base.pose.quaternion = {0, 0, std::sin(yaw / 2), std::cos(yaw / 2)};
        base.linear_velocity = base.angular_velocity = {0, 0, 0};
        imu.rpy[2] = yaw;
        return true;
    }
    std::optional<BackendLidarScan> read_lidar(std::string_view name) const override {
        if (name != "helios" && name != "bpearl")
            return {};
        bool upper = name == "helios";
        BackendLidarScan scan;
        scan.columns = 900;
        scan.layers = upper ? 50 : 64;
        scan.horizontal_fov = 2 * M_PI;
        scan.vertical_fov = upper ? 110 * M_PI / 180 : M_PI;
        scan.min_range = upper ? .09 : .058;
        scan.max_range = 100;
        scan.rate_hz = 20;
        scan.simulation_time = simulation_time();
        auto m = mounts[!upper];
        float c = cos(imu.rpy[2]), s = sin(imu.rpy[2]);
        for (int j = 0; j < 4; j++) {
            float x = m[j], y = m[j + 4];
            m[j] = c * x - s * y;
            m[j + 4] = s * x + c * y;
        }
        V origin;
        for (int i = 0; i < 3; ++i)
            origin[i] = base.pose.position[i] + m[4 * i + 3];
        std::vector<LocalRay> dynamic;
        for (size_t i = 0; i < geometry.size(); ++i) {
            auto &g = geometry[i];
            double yaw = g.yaw + leaves[i].angle;
            float cs = cos(yaw), sn = sin(yaw), x = origin[0] - g.pivot[0], y = origin[1] - g.pivot[1];
            dynamic.push_back({g.mesh, {cs * x + sn * y, cs * y - sn * x, origin[2] - g.pivot[2]}, cs, sn});
        }
        scan.trace = [m, origin, scene = building, dynamic = std::move(dynamic),
                      lo = scan.min_range](float x, float y, float z) {
            V d;
            for (int i = 0; i < 3; i++)
                d[i] = m[4 * i] * x + m[4 * i + 1] * y + m[4 * i + 2] * z;
            float t = scene->range(origin, d, 100);
            for (auto &door : dynamic) {
                V v{float(door.c * d[0] + door.s * d[1]), float(door.c * d[1] - door.s * d[0]), d[2]};
                t = std::min(t, door.mesh->range(door.p, v, std::min(t, 100.f), false));
            }
            return t >= lo ? t : INFINITY;
        };
        return scan;
    }
};
} // namespace
std::unique_ptr<SimulatorBackend> remote_backend(std::string engine, std::string endpoint, std::string root) {
    return std::make_unique<Remote>(engine, endpoint, root);
}
} // namespace shadow_dds
