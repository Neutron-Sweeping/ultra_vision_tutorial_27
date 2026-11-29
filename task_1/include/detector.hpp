#ifndef DETECTOR_HPP
#define DETECTOR_HPP

#include <vector>
#include <opencv2/opencv.hpp>

#include "armor.hpp"

namespace task
{
class Detector
{
public:
  // low_light_fallback: 用 170 一个装甲板都没找到时，是否退到 100 再试一次。
  // 单张暗图（vision/picture.jpg）需要打开；视频流保持关闭，避免误检。
  std::vector<Armor> detect(const cv::Mat & bgr_img, bool low_light_fallback = false);

private:
  bool check_geometry(const Lightbar & lightbar);
  bool check_geometry(const Armor & armor);

  Color get_color(const cv::Mat & bgr_img, const std::vector<cv::Point> & contour);
  cv::Mat get_pattern(const cv::Mat & bgr_img, const Armor & armor);
  
};

}  // namespace auto_aim

#endif