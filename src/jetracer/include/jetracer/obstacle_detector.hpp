// Vision-based obstacle detection using OpenCV
// Detects: stairs, grass, speed bumps, barriers, curbs
#pragma once

#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

namespace jetracer {

struct Obstacle {
  int type = 0;         // matches ObstacleInfo.msg constants
  double confidence = 0.0;
  cv::Rect bbox;
  double distance = -1.0;  // estimated distance in meters
};

class ObstacleDetector {
public:
  ObstacleDetector();

  // Process a frame and return detected obstacles
  std::vector<Obstacle> detect(const cv::Mat& frame);

  // Configuration
  void setCameraParams(double focal_length, double sensor_height);

private:
  double focal_length_ = 800.0;     // pixels (calibrated)
  double sensor_height_m_ = 0.15;   // meters from ground

  // Per-obstacle-type detectors
  double detectStairs(const cv::Mat& roi);
  double detectGrass(const cv::Mat& roi);
  double detectSpeedBump(const cv::Mat& roi);
  double detectBarrier(const cv::Mat& roi);
  double detectCurb(const cv::Mat& corners);

  // Feature extraction
  cv::Mat computeGradientMagnitude(const cv::Mat& gray);
  double computeTextureDensity(const cv::Mat& gray);
  double computeLineCount(const cv::Mat& edges);
  cv::Mat computeHSVHistogram(const cv::Mat& hsv);

  // Pre-processing
  cv::Mat preprocess(const cv::Mat& frame);
};

}  // namespace jetracer
