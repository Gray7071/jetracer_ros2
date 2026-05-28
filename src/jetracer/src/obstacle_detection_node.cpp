// Obstacle Detection Node — Vision-based obstacle recognition using OpenCV
// Detects: stairs, grass, speed bumps, barriers, curbs
// Uses color/texture analysis + edge detection

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <jetracer/msg/obstacle_info.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <jetracer/obstacle_detector.hpp>
#include <opencv2/opencv.hpp>

namespace jetracer {

// --- ObstacleDetector Implementation ---

ObstacleDetector::ObstacleDetector() = default;

cv::Mat ObstacleDetector::preprocess(const cv::Mat& frame) {
  cv::Mat resized;
  cv::resize(frame, resized, cv::Size(640, 480));
  return resized;
}

cv::Mat ObstacleDetector::computeGradientMagnitude(const cv::Mat& gray) {
  cv::Mat grad_x, grad_y;
  cv::Sobel(gray, grad_x, CV_32F, 1, 0, 3);
  cv::Sobel(gray, grad_y, CV_32F, 0, 1, 3);
  cv::Mat magnitude;
  cv::magnitude(grad_x, grad_y, magnitude);
  return magnitude;
}

double ObstacleDetector::computeTextureDensity(const cv::Mat& gray) {
  cv::Mat laplacian, mean, stddev;
  cv::Laplacian(gray, laplacian, CV_64F);
  cv::meanStdDev(laplacian, mean, stddev);
  return stddev.at<double>(0, 0);
}

double ObstacleDetector::computeLineCount(const cv::Mat& edges) {
  std::vector<cv::Vec4i> lines;
  cv::HoughLinesP(edges, lines, 1, CV_PI / 180, 50, 30, 10);
  return static_cast<double>(lines.size());
}

cv::Mat ObstacleDetector::computeHSVHistogram(const cv::Mat& hsv) {
  int h_bins = 30, s_bins = 32;
  int hist_size[] = {h_bins, s_bins};
  float h_range[] = {0, 180};
  float s_range[] = {0, 256};
  const float* ranges[] = {h_range, s_range};
  int channels[] = {0, 1};

  cv::Mat hist;
  cv::calcHist(&hsv, 1, channels, cv::Mat(), hist, 2, hist_size, ranges);
  cv::normalize(hist, hist, 0, 1, cv::NORM_MINMAX);
  return hist;
}

double ObstacleDetector::detectStairs(const cv::Mat& roi) {
  // Stairs: strong horizontal edge pattern with regular spacing
  cv::Mat edges;
  cv::Canny(roi, edges, 50, 150);
  double lines = computeLineCount(edges);

  // Check horizontal line dominance
  std::vector<cv::Vec4i> all_lines;
  cv::HoughLinesP(edges, all_lines, 1, CV_PI / 180, 50, 30, 10);

  int horizontal_count = 0;
  for (const auto& l : all_lines) {
    double angle = std::atan2(l[3] - l[1], l[2] - l[0]) * 180.0 / CV_PI;
    if (std::abs(angle) < 20.0 || std::abs(angle - 180.0) < 20.0)
      horizontal_count++;
  }

  double ratio = (all_lines.size() > 0) ?
                 static_cast<double>(horizontal_count) / all_lines.size() : 0.0;

  // Score: high horizontal line ratio + dense texture
  double texture = computeTextureDensity(roi) / 100.0;
  return std::min(1.0, ratio * 0.7 + std::min(1.0, lines / 30.0) * 0.3 + texture * 0.2);
}

double ObstacleDetector::detectGrass(const cv::Mat& roi) {
  // Grass: high texture variance + green-dominant color
  double texture = computeTextureDensity(roi);

  cv::Mat hsv;
  cv::cvtColor(roi, hsv, cv::COLOR_BGR2HSV);

  // Green mask in HSV
  cv::Mat green_mask;
  cv::inRange(hsv, cv::Scalar(35, 40, 40), cv::Scalar(85, 255, 255), green_mask);
  double green_ratio = static_cast<double>(cv::countNonZero(green_mask)) /
                       (roi.rows * roi.cols);

  // Combined score
  double texture_score = std::min(1.0, texture / 80.0);
  return green_ratio * 0.6 + texture_score * 0.4;
}

double ObstacleDetector::detectSpeedBump(const cv::Mat& roi) {
  // Speed bump: horizontal bulge in the road with shadow underneath
  cv::Mat gray;
  cv::cvtColor(roi, gray, cv::COLOR_BGR2GRAY);

  // Bottom portion tends to have stronger shadow
  int h = roi.rows;
  cv::Mat bottom = gray(cv::Rect(0, h * 2 / 3, roi.cols, h / 3));
  cv::Mat top = gray(cv::Rect(0, 0, roi.cols, h / 3));

  cv::Scalar bottom_mean = cv::mean(bottom);
  cv::Scalar top_mean = cv::mean(top);

  // Shadow difference: bottom darker than top
  double shadow_score = std::clamp((top_mean[0] - bottom_mean[0]) / 50.0, 0.0, 1.0);

  // Edge detection for the bump contour
  cv::Mat edges;
  cv::Canny(gray, edges, 30, 90);
  double lines = computeLineCount(edges);
  double edge_score = std::min(1.0, lines / 20.0);

  return shadow_score * 0.5 + edge_score * 0.5;
}

double ObstacleDetector::detectBarrier(const cv::Mat& roi) {
  // Barrier: large vertical/solid object with distinct color from road
  cv::Mat hsv;
  cv::cvtColor(roi, hsv, cv::COLOR_BGR2HSV);

  // Check for non-road colors (road is typically gray/brown)
  cv::Mat non_road;
  cv::inRange(hsv, cv::Scalar(0, 0, 0), cv::Scalar(180, 30, 180), non_road);

  cv::Mat not_black;
  cv::inRange(hsv, cv::Scalar(0, 0, 30), cv::Scalar(180, 255, 255), not_black);

  cv::Mat combined;
  cv::bitwise_and(non_road, not_black, combined);
  double obstacle_ratio = static_cast<double>(cv::countNonZero(combined)) /
                          (roi.rows * roi.cols);

  // Edge density
  cv::Mat gray, edges;
  cv::cvtColor(roi, gray, cv::COLOR_BGR2GRAY);
  cv::Canny(gray, edges, 50, 150);
  double edge_density = static_cast<double>(cv::countNonZero(edges)) /
                        (roi.cols * roi.rows);

  return std::min(1.0, obstacle_ratio * 0.6 + edge_density * 20.0 * 0.4);
}

double ObstacleDetector::detectCurb(const cv::Mat& corners) {
  // Curb/right-angle turn: strong corner responses along a boundary
  double corner_density = static_cast<double>(cv::countNonZero(corners)) /
                          (corners.rows * corners.cols);
  return std::min(1.0, corner_density * 50.0);
}

std::vector<Obstacle> ObstacleDetector::detect(const cv::Mat& frame) {
  cv::Mat processed = preprocess(frame);
  cv::Mat hsv, gray, edges, corners;
  cv::cvtColor(processed, gray, cv::COLOR_BGR2GRAY);
  cv::cvtColor(processed, hsv, cv::COLOR_BGR2HSV);
  cv::Canny(gray, edges, 50, 150);
  cv::cornerHarris(gray, corners, 2, 3, 0.04);

  std::vector<Obstacle> results;

  // Split frame into regions: far, mid, near
  int h = processed.rows, w = processed.cols;
  struct Region { cv::Rect rect; double distance; };
  std::vector<Region> regions = {
    {cv::Rect(0, 0, w, h / 3), 3.0},           // Far
    {cv::Rect(0, h / 3, w, h / 3), 1.5},        // Mid
    {cv::Rect(0, h * 2 / 3, w, h / 3), 0.5},    // Near
  };

  for (const auto& region : regions) {
    cv::Mat roi_gray = gray(region.rect);
    cv::Mat roi_hsv = hsv(region.rect);
    cv::Mat roi_edges = edges(region.rect);
    cv::Mat roi_corners = corners(region.rect);

    // Check each obstacle type
    auto check = [&](int type, double score, double thresh) {
      if (score > thresh) {
        Obstacle obs;
        obs.type = type;
        obs.confidence = score;
        obs.bbox = region.rect;
        obs.distance = region.distance;
        results.push_back(obs);
      }
    };

    check(1, detectStairs(roi_edges), 0.5);      // Stairs
    check(2, detectGrass(roi_hsv), 0.4);          // Grass
    check(3, detectSpeedBump(roi_gray), 0.4);     // Speed bump
    check(4, detectBarrier(roi_hsv), 0.5);         // Barrier
    check(5, detectCurb(roi_corners), 0.3);        // Curb
  }

  return results;
}

// --- ROS2 Node ---

class ObstacleDetectionNode : public rclcpp::Node {
public:
  ObstacleDetectionNode() : Node("obstacle_detection_node") {
    this->declare_parameter<std::string>("camera_topic", "/camera/image_raw");
    this->declare_parameter<double>("confidence_threshold", 0.4);
    this->declare_parameter<int>("process_every_n_frames", 3);

    pub_obstacle_ = this->create_publisher<jetracer::msg::ObstacleInfo>(
        "/sensor/obstacle", 10);

    sub_image_ = this->create_subscription<sensor_msgs::msg::Image>(
        this->get_parameter("camera_topic").as_string(), 10,
        std::bind(&ObstacleDetectionNode::onImage, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "Obstacle detection node started");
  }

private:
  void onImage(const sensor_msgs::msg::Image::SharedPtr msg) {
    frame_count_++;
    if (frame_count_ % this->get_parameter("process_every_n_frames").as_int() != 0)
      return;

    try {
      cv::Mat frame = cv_bridge::toCvCopy(msg, "bgr8")->image;
      auto obstacles = detector_.detect(frame);

      double min_confidence = this->get_parameter("confidence_threshold").as_double();

      for (const auto& obs : obstacles) {
        if (obs.confidence < min_confidence) continue;

        auto out = jetracer::msg::ObstacleInfo();
        out.header.stamp = this->now();
        out.header.frame_id = "camera_link";
        out.obstacle_type = obs.type;
        out.confidence = obs.confidence;
        out.distance = obs.distance;
        out.position_x = (obs.bbox.x + obs.bbox.width / 2.0) / frame.cols * 2.0 - 1.0;
        out.position_y = (obs.bbox.y + obs.bbox.height / 2.0) / frame.rows * 2.0 - 1.0;
        out.area_ratio = static_cast<double>(obs.bbox.area()) / (frame.rows * frame.cols);

        pub_obstacle_->publish(out);
      }
    } catch (const cv_bridge::Exception& e) {
      RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                            "CV bridge error: %s", e.what());
    }
  }

  ObstacleDetector detector_;
  int frame_count_ = 0;

  rclcpp::Publisher<jetracer::msg::ObstacleInfo>::SharedPtr pub_obstacle_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
};

}  // namespace jetracer

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<jetracer::ObstacleDetectionNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
