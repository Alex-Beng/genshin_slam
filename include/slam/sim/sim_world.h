#ifndef SLAM_SIM_SIM_WORLD_H
#define SLAM_SIM_SIM_WORLD_H

#include <Eigen/Core>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

namespace slam {
namespace sim {

struct SimWorldConfig {
    double width_m = 80.0;
    double depth_m = 80.0;
    double world_px_per_m = 20.0;
    double minimap_px_per_m_at_1080p = 4.0;
    unsigned seed = 20261229u;
    int building_count = 24;
    bool repeated_texture = false;
    bool low_texture = false;
};

struct SimObject {
    int id = -1;
    std::string name;
    std::string type;
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    Eigen::Vector3d size = Eigen::Vector3d(1.0, 1.0, 1.0);
    double yaw = 0.0;
    cv::Scalar color = cv::Scalar(120, 120, 120);
    int semantic_id = 0;
    bool walkable = false;
    bool obstacle = true;
};

class SimWorld {
public:
    explicit SimWorld(SimWorldConfig config = {});

    const SimWorldConfig& config() const { return config_; }
    void generate();

    int widthPx() const { return world_map_.cols; }
    int heightPx() const { return world_map_.rows; }
    double mapPxPerM() const { return config_.world_px_per_m; }
    double minimapPxPerM1080p() const {
        return config_.minimap_px_per_m_at_1080p;
    }

    const cv::Mat& worldMap() const { return world_map_; }
    const cv::Mat& walkableMask() const { return walkable_mask_; }
    const cv::Mat& obstacleMask() const { return obstacle_mask_; }
    const cv::Mat& semanticMap() const { return semantic_map_; }
    const std::vector<SimObject>& objects() const { return objects_; }

    cv::Point2d worldToMap(double x, double z) const;
    bool mapToWorld(const cv::Point2d& px, double& x, double& z) const;
    cv::Vec3b sampleWorldMap(double x, double z) const;
    int semanticAt(double x, double z) const;
    cv::Scalar semanticColor(int semantic_id) const;
    bool isWalkable(double x, double z) const;
    bool isObstacle(double x, double z) const;
    bool isLowTexture(double x, double z) const;

    bool saveMaps(const std::string& map_dir,
                  std::string* error = nullptr) const;

private:
    SimWorldConfig config_;
    cv::Mat world_map_;
    cv::Mat walkable_mask_;
    cv::Mat obstacle_mask_;
    cv::Mat semantic_map_;
    cv::Mat semantic_index_;
    cv::Mat low_texture_mask_;
    std::vector<SimObject> objects_;

    cv::Point mapPoint(double x, double z) const;
    void drawBaseTerrain();
    void drawRoadsAndPlaza();
    void drawRepeatedTexture();
    void generateObjects();
    void drawObjects();
    void drawMasks();
    void addFineDetail();
    void setSemantic(int semantic_id, const std::vector<cv::Point>& polygon);
};

} // namespace sim
} // namespace slam

#endif // SLAM_SIM_SIM_WORLD_H
