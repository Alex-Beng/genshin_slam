#ifndef SLAM_MINIMAP_MAPPER_H
#define SLAM_MINIMAP_MAPPER_H

#include "slam/minimap_odom.h"
#include "slam/pose_graph_2d.h"
#include "slam/types.h"
#include "slam/video_observation.h"
#include <opencv2/core.hpp>
#include <cstdint>
#include <string>
#include <vector>

namespace slam {

struct MinimapMapperConfig {
    int keyframe_min_translation_px = 18;
    double keyframe_min_rotation_rad = 0.12;
    int keyframe_max_frame_gap = 15;
    int loop_min_keyframe_gap = 4;
    double loop_search_radius_px = 90.0;
    int loop_min_inliers = 35;
    double loop_max_translation_error_px = 20.0;
    double loop_max_rotation_error_rad = 0.30;
    double odom_min_confidence = 0.10;
    double max_step_translation_px = 70.0;
    double max_step_rotation_rad = 0.80;
    int lost_frames_for_new_segment = 3;
    int lost_frames_for_reset = 4;
    int max_keyframes = 500;
    int max_texture_dim = 4096;
    bool enable_loop_closure = true;
    bool enable_pose_graph = true;
    bool use_player_marker_yaw = true;
};

struct MinimapTrajectoryPoint {
    double timestamp = 0.0;
    int frame_index = -1;
    double x = 0.0;
    double z = 0.0;
    double yaw = 0.0;
    float confidence = 0.0f;
    uint32_t segment_id = 0;
    bool valid = false;
};

struct MinimapKeyframe {
    int id = -1;
    int frame_index = -1;
    double timestamp = 0.0;
    SE2 T_map_from_frame;
    cv::Point2f frame_center;
    double confidence = 0.0;
    bool loop_closure = false;
};

struct MinimapMapData {
    cv::Mat texture;
    cv::Mat mask;
    double origin_x = 0.0;
    double origin_z = 0.0;
    int width = 0;
    int height = 0;
    bool truncated = false;
    int keyframes_stitched = 0;
};

class MinimapMapper {
public:
    explicit MinimapMapper(MinimapMapperConfig config = {});

    void reset();
    bool addFrame(const MinimapObservation& observation,
                  MinimapTrajectoryPoint& point);

    bool buildMap(MinimapMapData& map) const;
    bool saveMap(const std::string& texture_path,
                 const std::string& mask_path) const;

    const std::vector<MinimapTrajectoryPoint>& trajectory() const {
        return trajectory_;
    }
    std::vector<MinimapKeyframe> keyframes() const;
    int loopClosureCount() const { return loop_closures_; }
    int poseGraphOptimizations() const { return graph_optimizations_; }
    int segmentId() const { return segment_id_; }
    bool trackingLost() const { return lost_streak_ > 0; }
    const MinimapOdom& odometry() const { return odom_; }
    const MinimapOdomResult& lastOdom() const { return last_odom_; }
    const PoseGraph2D& poseGraph() const { return graph_; }

private:
    struct KeyframeData {
        MinimapKeyframe keyframe;
        cv::Mat clean;
        cv::Mat valid_mask;
        cv::Mat stitch_mask;
    };

    MinimapMapperConfig config_;
    MinimapOdom odom_;
    MinimapOdomResult last_odom_;
    PoseGraph2D graph_;
    std::vector<KeyframeData> keyframes_;
    std::vector<MinimapTrajectoryPoint> trajectory_;

    bool have_pose_ = false;
    bool have_prev_clean_ = false;
    SE2 T_current_;
    cv::Point2f last_center_;
    double last_yaw_ = 0.0;
    int segment_id_ = 0;
    int lost_streak_ = 0;
    int loop_closures_ = 0;
    int graph_optimizations_ = 0;
    int max_trajectory_points_ = 200000;

    static SE2 inverseSimilarity(const MinimapOdomResult& odom);
    static SE2 inverseSimilarity(const MinimapSimilarity& sim);
    static Eigen::Vector2d characterCenter(const SE2& T,
                                          const cv::Point2f& center);
    double updateYaw(const MinimapObservation& observation,
                     const SE2& T_frame_to_map, double fallback) const;
    bool shouldAddKeyframe(const MinimapObservation& observation,
                           const SE2& T_current) const;
    void addKeyframe(const MinimapObservation& observation,
                     const cv::Point2f& center, double confidence);
    void detectLoopClosure(int current_keyframe);
    void optimizePoseGraph();
};

} // namespace slam

#endif // SLAM_MINIMAP_MAPPER_H
