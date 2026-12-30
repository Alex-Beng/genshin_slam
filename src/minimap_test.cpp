#include "slam/capture.h"
#include "slam/minimap_cleaner.h"
#include "slam/minimap_detector.h"
#include "slam/minimap_odom.h"
#include "slam/minimap_pipeline.h"
#include <opencv2/imgproc.hpp>
#include <cmath>
#include <iostream>
#include <string>

using namespace slam;

namespace {

int g_failures = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    std::cout << "  [" << (ok ? "PASS" : "FAIL") << "] " << name;
    if (!detail.empty()) std::cout << " (" << detail << ")";
    std::cout << "\n";
    if (!ok) ++g_failures;
}

cv::Mat makeTexture(int width, int height, unsigned seed) {
    cv::RNG rng(seed);
    cv::Mat image(height, width, CV_8UC3, cv::Scalar(118, 122, 120));
    for (int i = 0; i < width * height / 180; ++i) {
        const int x = rng.uniform(0, width);
        const int y = rng.uniform(0, height);
        const int w = rng.uniform(4, 28);
        const int h = rng.uniform(3, 18);
        const cv::Scalar color(rng.uniform(20, 240), rng.uniform(20, 240),
                               rng.uniform(20, 240));
        if (i % 2 == 0) {
            cv::rectangle(image, cv::Rect(x, y, w, h), color, -1);
        } else {
            cv::circle(image, cv::Point(x, y), w / 2, color, -1);
        }
    }
    for (int i = 0; i < 200; ++i) {
        cv::line(image, cv::Point(rng.uniform(0, width), rng.uniform(0, height)),
                 cv::Point(rng.uniform(0, width), rng.uniform(0, height)),
                 cv::Scalar(rng.uniform(0, 255), rng.uniform(0, 255),
                            rng.uniform(0, 255)),
                 1);
    }
    return image;
}

cv::Mat makeGameFrame(const cv::Point2f& minimap_center,
                      unsigned seed = 7u) {
    cv::Mat frame = makeTexture(1920, 1080, seed + 100);
    cv::Mat minimap = makeTexture(214, 214, seed);
    cv::circle(frame, cv::Point((int)std::round(minimap_center.x),
                               (int)std::round(minimap_center.y)),
               107, cv::Scalar(0, 0, 0), -1, cv::LINE_AA);
    cv::Mat mask = cv::Mat::zeros(minimap.size(), CV_8U);
    cv::circle(mask, cv::Point(107, 107), 104, cv::Scalar(255), -1,
               cv::LINE_AA);
    const int x0 = (int)std::round(minimap_center.x - 107.0f);
    const int y0 = (int)std::round(minimap_center.y - 107.0f);
    cv::Rect dst(x0, y0, minimap.cols, minimap.rows);
    dst &= cv::Rect(0, 0, frame.cols, frame.rows);
    if (dst.width <= 0 || dst.height <= 0) return frame;
    cv::Mat src_mask = mask(cv::Rect(dst.x - x0, dst.y - y0, dst.width, dst.height));
    minimap(cv::Rect(dst.x - x0, dst.y - y0, dst.width, dst.height))
        .copyTo(frame(dst), src_mask);
    return frame;
}

void testDetectorAndCleaner() {
    std::cout << "\nMinimap detector and cleaner\n";
    MinimapDetector detector;
    MinimapRegion region;
    cv::Mat frame = makeGameFrame(cv::Point2f(168.0f, 124.0f));
    const bool detected = detector.detect(frame, region);
    check(detected && region.valid, "detect synthetic minimap");
    check(std::abs(region.center.x - 168.0f) <= 2.5f &&
              std::abs(region.center.y - 124.0f) <= 2.5f,
          "detected center near reference",
          "center=" + std::to_string(region.center.x) + "," +
              std::to_string(region.center.y));
    check(std::abs(region.radius - 106.0f) <= 4.0f,
          "detected radius near reference",
          "radius=" + std::to_string(region.radius));
    check(region.confidence > 0.55f, "detection confidence",
          "confidence=" + std::to_string(region.confidence));

    detector.reset();
    cv::Mat shifted = makeGameFrame(cv::Point2f(176.0f, 119.0f), 11u);
    MinimapRegion shifted_region;
    const bool shifted_ok = detector.detect(shifted, shifted_region);
    check(shifted_ok && std::abs(shifted_region.center.x - 176.0f) <= 3.0f &&
              std::abs(shifted_region.center.y - 119.0f) <= 3.0f,
          "detect shifted minimap within search window",
          "center=" + std::to_string(shifted_region.center.x) + "," +
              std::to_string(shifted_region.center.y));

    detector.reset();
    cv::Mat blank(1080, 1920, CV_8UC3, cv::Scalar(120, 120, 120));
    MinimapRegion blank_region;
    check(!detector.detect(blank, blank_region),
          "reject uniform frame without minimap");

    if (detected) {
        cv::Mat raw = frame(region.roi).clone();
        const cv::Point2f local_center(region.center.x - region.roi.x,
                                       region.center.y - region.roi.y);
        cv::rectangle(raw,
                      cv::Rect((int)local_center.x - 2,
                               (int)local_center.y - 7, 4, 18),
                      cv::Scalar(255, 255, 255), -1);
        MinimapCleaner cleaner;
        MinimapCleanResult clean;
        const bool clean_ok = cleaner.clean(raw, region, clean);
        check(clean_ok && clean.valid, "clean synthetic minimap",
              "overall=" + std::to_string(clean.quality.overall));
        check(clean.valid_mask.size() == raw.size() &&
                  clean.valid_mask.at<uchar>((int)local_center.y,
                                             (int)local_center.x) == 0,
              "mask center player marker");
        check(clean.valid_mask.at<uchar>(0, 0) == 0,
              "mask minimap border/corners");
        check(clean.valid_mask.at<uchar>(
                  (int)local_center.y, (int)local_center.x + 45) == 255,
              "keep central map region");
        check(clean.stitch_mask.at<uchar>((int)local_center.y,
                                          (int)local_center.x) != 0,
              "stitch mask keeps inpainted center");
        check(clean.player.valid, "detect player marker",
              "confidence=" + std::to_string(clean.player.confidence));
        check(clean.quality.valid_fraction > 0.45f &&
                  clean.quality.valid_fraction < 0.98f,
              "valid fraction in expected range",
              "valid_fraction=" +
                  std::to_string(clean.quality.valid_fraction));
    }
}

void testOdometry() {
    std::cout << "\nMinimap odometry\n";
    cv::Mat base = makeTexture(700, 700, 42u);
    cv::Mat ref = base(cv::Rect(200, 200, 214, 214)).clone();
    cv::Mat cur = base(cv::Rect(188, 207, 214, 214)).clone();

    MinimapOdom odom;
    odom.setReference(ref);
    MinimapOdomResult res = odom.odometry(cur);
    check(res.valid && res.translation_valid, "estimate translation similarity",
          "inliers=" + std::to_string(res.inliers));
    check(std::abs(res.dx_px - 12.0) < 1.5 &&
              std::abs(res.dz_px + 7.0) < 1.5,
          "translation sign and magnitude",
          "dx=" + std::to_string(res.dx_px) +
              " dz=" + std::to_string(res.dz_px));
    check(res.confidence > 0.35, "translation confidence",
          "confidence=" + std::to_string(res.confidence));

    cv::Mat rotation =
        cv::getRotationMatrix2D(cv::Point2f(107.0f, 107.0f), 10.0, 1.0);
    cv::Mat rotated;
    cv::warpAffine(ref, rotated, rotation, ref.size(), cv::INTER_LINEAR,
                   cv::BORDER_REPLICATE);
    odom.setReference(ref);
    MinimapOdomResult rot_res = odom.odometry(rotated);
    const double expected_yaw = -10.0 * CV_PI / 180.0;
    check(rot_res.valid, "estimate rotation similarity",
          "inliers=" + std::to_string(rot_res.inliers));
    check(std::abs(rot_res.dyaw - expected_yaw) < 0.035,
          "rotation sign and magnitude",
          "dyaw=" + std::to_string(rot_res.dyaw));
    check(std::abs(rot_res.scale - 1.0) < 0.04,
          "similarity scale near one",
          "scale=" + std::to_string(rot_res.scale));
}

void testVideoCapture(const std::string& video_path) {
    std::cout << "\nVideo frame timestamps\n";
    if (video_path.empty()) {
        std::cout << "  [SKIP] no video path supplied\n";
        return;
    }
    VideoFileCapture capture(video_path);
    if (!capture.init()) {
        std::cout << "  [SKIP] cannot open video: " << video_path << "\n";
        return;
    }
    std::cout << "  video frames=" << capture.frameCount()
              << " fps=" << capture.fps() << "\n";
    VideoFrame frame0, frame1;
    const bool got0 = capture.readFrame(frame0);
    const bool got1 = capture.readFrame(frame1);
    check(got0 && got1 && frame0.valid() && frame1.valid(),
          "read timestamped frames");
    check(frame0.frame_index == 0 && frame1.frame_index == 1,
          "frame index increments");
    check(frame1.timestamp > frame0.timestamp,
          "timestamp increases",
          "t0=" + std::to_string(frame0.timestamp) +
              " t1=" + std::to_string(frame1.timestamp));

    MinimapPipeline pipeline;
    MinimapObservation observation;
    const bool observed = pipeline.observe(frame0, observation);
    check(observed && observation.valid, "observe first video frame",
          "region=" + std::to_string(observation.region.center.x) + "," +
              std::to_string(observation.region.center.y) + " r=" +
              std::to_string(observation.region.radius) + " conf=" +
              std::to_string(observation.region.confidence) + " roi=" +
              std::to_string(observation.region.roi.x) + "," +
              std::to_string(observation.region.roi.y) + "," +
              std::to_string(observation.region.roi.width) + "," +
              std::to_string(observation.region.roi.height));
    check(observation.detection_confidence > 0.35f &&
              observation.quality.overall > 0.2f,
          "observation has confidence and quality",
          "det=" + std::to_string(observation.detection_confidence) +
              " quality=" + std::to_string(observation.quality.overall));
    capture.release();
}

} // namespace

int main(int argc, char** argv) {
    const std::string video_path = argc > 1 ? argv[1] : "";
    testDetectorAndCleaner();
    testOdometry();
    testVideoCapture(video_path);
    std::cout << "\n";
    if (g_failures == 0) {
        std::cout << "All minimap checks passed.\n";
        return 0;
    }
    std::cout << g_failures << " minimap check(s) FAILED.\n";
    return 1;
}
