#ifndef SLAM_MINIMAP_ODOM_H
#define SLAM_MINIMAP_ODOM_H

#include <opencv2/opencv.hpp>

namespace slam {

struct MinimapSimilarity {
    bool valid = false;
    double tx = 0.0;
    double ty = 0.0;
    double yaw = 0.0;
    double scale = 1.0;
    int matches = 0;
    int inliers = 0;
    double confidence = 0.0;
    cv::Matx23d ref_to_cur = cv::Matx23d::eye();
};

// Result of minimap inter-frame odometry.
struct MinimapOdomResult {
    bool valid = false;
    bool translation_valid = false;
    bool rotation_valid = false;
    double dx_px = 0.0;
    double dz_px = 0.0;
    double dyaw = 0.0;
    double scale = 1.0;
    int matches = 0;
    int inliers = 0;
    double confidence = 0.0;
    cv::Matx23d ref_to_cur = cv::Matx23d::eye();
};

class MinimapOdom {
public:
    MinimapOdom();

    void setReference(const cv::Mat& minimap,
                      const cv::Mat& valid_mask = cv::Mat());
    void reset();

    MinimapOdomResult odometry(const cv::Mat& minimap,
                               const cv::Mat& valid_mask = cv::Mat());

    bool estimateSimilarity(const cv::Mat& ref, const cv::Mat& cur,
                            const cv::Mat& ref_mask, const cv::Mat& cur_mask,
                            MinimapSimilarity& out) const;

private:
    cv::Mat ref_;
    cv::Mat ref_mask_;
    bool have_ref_ = false;
    cv::Ptr<cv::ORB> orb_;

    double rotationAngle(const cv::Mat& minimap, const cv::Mat& ref,
                         double* response = nullptr) const;
};

} // namespace slam

#endif // SLAM_MINIMAP_ODOM_H
