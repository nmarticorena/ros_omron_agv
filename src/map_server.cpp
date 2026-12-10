#include <ArNetworking/ArNetworking.h>
#include <Aria/Aria.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <thread>
#include <vector>

#include <nav_msgs/msg/map_meta_data.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>

namespace {

using namespace std::chrono_literals;
constexpr int fallback_resolution_mm = 50;
constexpr size_t max_map_cells = 64 * 1024 * 1024;

class MapDownload {
public:
    explicit MapDownload(rclcpp::Logger logger) : logger_(logger) {}

    bool request(ArClientBase &client) {
        if (client.dataExists("getMapName")) {
            client.addHandler("getMapName", &name_cb_);
            client.requestOnce("getMapName");
        }
        return client.dataExists("getMap") && client.addHandler("getMap", &map_cb_) &&
               client.requestOnce("getMap");
    }

    bool complete() const { return complete_.load(); }
    ArMap &map() { return map_; }

private:
    void onName(ArNetPacket *packet) {
        char name[512]{};
        packet->bufToStr(name, sizeof(name));
        RCLCPP_INFO(logger_, "AGV map: %s", name[0] ? name : "(unnamed)");
    }

    void onMap(ArNetPacket *packet) {
        if (complete()) {
            return;
        }
        // ARIA servers use either an empty string or a packet without a payload.
        char line[10000]{};
        if (packet->getDataReadLength() != packet->getDataLength()) {
            packet->bufToStr(line, sizeof(line));
            if (!packet->isValid()) {
                return;
            }
        }
        if (!line[0]) {
            complete_ = true;
            return;
        }
        if (std::strcmp(line, "2D-Map-Ex4") == 0) {
            // Preserve the legacy driver's Ex4 fallback for this ARIA release.
            line[6] = '\0';
        }
        map_.parseLine(line);
    }

    rclcpp::Logger logger_;
    ArMap map_;
    std::atomic<bool> complete_{false};
    ArFunctor1C<MapDownload, ArNetPacket *> name_cb_{this, &MapDownload::onName};
    ArFunctor1C<MapDownload, ArNetPacket *> map_cb_{this, &MapDownload::onMap};
};

nav_msgs::msg::OccupancyGrid makeGrid(ArMap &map, const rclcpp::Time &stamp) {
    struct Scan {
        const std::vector<ArPose> *points;
        const std::vector<ArLineSegment> *lines;
    };

    std::vector<Scan> scans;
    double min_x = std::numeric_limits<double>::infinity();
    double min_y = min_x;
    double max_x = -min_x;
    double max_y = -min_x;
    int resolution_mm = 0;
    const auto include = [&](double x, double y) {
        min_x = std::min(min_x, x);
        min_y = std::min(min_y, y);
        max_x = std::max(max_x, x);
        max_y = std::max(max_y, y);
    };

    // The network thread has joined, so the scan vectors remain stable.
    map.parsingComplete();
    for (const auto &type : map.getScanTypes()) {
        auto *points = map.getPoints(type.c_str());
        auto *lines = map.getLines(type.c_str());
        scans.push_back({points, lines});
        const int scan_resolution = map.getResolution(type.c_str());
        if (scan_resolution > 0 && (resolution_mm == 0 || scan_resolution < resolution_mm)) {
            resolution_mm = scan_resolution;
        }
        if (points) {
            for (const auto &point : *points) {
                include(point.getX(), point.getY());
            }
        }
        if (lines) {
            for (const auto &line : *lines) {
                include(line.getX1(), line.getY1());
                include(line.getX2(), line.getY2());
            }
        }
    }
    if (!std::isfinite(min_x) || !std::isfinite(min_y)) {
        throw std::runtime_error("The AGV map contains no points or lines");
    }
    if (resolution_mm == 0) {
        resolution_mm = fallback_resolution_mm;
    }
    const double columns = std::floor((max_x - min_x) / resolution_mm) + 1;
    const double rows = std::floor((max_y - min_y) / resolution_mm) + 1;
    if (columns < 1 || rows < 1 || !(columns * rows <= max_map_cells)) {
        throw std::runtime_error("The AGV map exceeds the occupancy grid size limit");
    }

    nav_msgs::msg::OccupancyGrid grid;
    grid.header.frame_id = "map";
    grid.header.stamp = stamp;
    grid.info.map_load_time = stamp;
    grid.info.width = static_cast<uint32_t>(columns);
    grid.info.height = static_cast<uint32_t>(rows);
    grid.info.resolution = resolution_mm / 1000.0;
    grid.info.origin.position.x = min_x / 1000.0;
    grid.info.origin.position.y = min_y / 1000.0;
    grid.info.origin.orientation.w = 1.0;
    grid.data.resize(static_cast<size_t>(grid.info.width) * grid.info.height);

    const auto column = [&](double x) { return static_cast<int>((x - min_x) / resolution_mm); };
    const auto row = [&](double y) { return static_cast<int>((y - min_y) / resolution_mm); };
    const auto mark = [&](int x, int y) {
        grid.data[static_cast<size_t>(y) * grid.info.width + x] = 100;
    };

    for (const auto &scan : scans) {
        if (scan.points) {
            for (const auto &point : *scan.points) {
                mark(column(point.getX()), row(point.getY()));
            }
        }
        if (scan.lines) {
            for (const auto &line : *scan.lines) {
                int x = column(line.getX1());
                int y = row(line.getY1());
                const int end_x = column(line.getX2());
                const int end_y = row(line.getY2());
                const int dx = std::abs(end_x - x);
                const int dy = -std::abs(end_y - y);
                const int step_x = x < end_x ? 1 : -1;
                const int step_y = y < end_y ? 1 : -1;
                int error = dx + dy;
                while (true) {
                    mark(x, y);
                    if (x == end_x && y == end_y) {
                        break;
                    }
                    const int twice_error = 2 * error;
                    if (twice_error >= dy) {
                        error += dy;
                        x += step_x;
                    }
                    if (twice_error <= dx) {
                        error += dx;
                        y += step_y;
                    }
                }
            }
        }
    }
    return grid;
}

void publishMap(const rclcpp::Node::SharedPtr &node) {
    const auto host = node->declare_parameter<std::string>("host", "10.10.10.10");
    const auto port = node->declare_parameter<std::string>("port", "7272");
    const auto user = node->declare_parameter<std::string>("user", "steve");
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    auto map_pub = node->create_publisher<nav_msgs::msg::OccupancyGrid>("map", qos);
    auto metadata_pub = node->create_publisher<nav_msgs::msg::MapMetaData>("map_metadata", qos);

    MapDownload download(node->get_logger());
    {
        ArClientBase client;
        client.enforceProtocolVersion("5MTX");
        ArArgumentBuilder args;
        args.addPlain("-host");
        args.addPlain(host.c_str());
        args.addPlain("-p");
        args.addPlain(port.c_str());
        args.addPlain("-u");
        args.addPlain(user.c_str());
        args.addPlain("-np");
        ArClientSimpleConnector connector(&args);
        connector.parseArgs();
        if (!connector.connectClient(&client)) {
            throw std::runtime_error("Could not connect to Omron at " + host + ":" + port);
        }
        RCLCPP_INFO(node->get_logger(), "Connected to Omron at %s:%s, requesting map",
                    host.c_str(), port.c_str());
        if (!download.request(client)) {
            client.disconnect();
            throw std::runtime_error("The AGV did not accept the getMap request");
        }
        client.runAsync();
        const auto deadline = std::chrono::steady_clock::now() + 60s;
        while (rclcpp::ok() && client.isConnected() && !download.complete() &&
               std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(50ms);
        }
        client.stopRunning();
        client.join();
        if (client.isConnected()) {
            client.disconnect();
        }
    }

    if (!rclcpp::ok()) {
        return;
    }
    if (!download.complete()) {
        throw std::runtime_error("AGV map transfer did not finish before timeout or disconnect");
    }

    const auto grid = makeGrid(download.map(), node->now());
    metadata_pub->publish(grid.info);
    map_pub->publish(grid);
    RCLCPP_INFO(node->get_logger(), "Published %u x %u map at %.3f m/cell",
                grid.info.width, grid.info.height, grid.info.resolution);
    rclcpp::spin(node);
}

}  // namespace

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    Aria::init(Aria::SIGHANDLE_NONE);
    int result = 0;
    try {
        publishMap(rclcpp::Node::make_shared("map"));
    } catch (const std::exception &error) {
        RCLCPP_ERROR(rclcpp::get_logger("map"), "%s", error.what());
        result = 1;
    }
    Aria::shutdown();
    rclcpp::shutdown();
    return result;
}
