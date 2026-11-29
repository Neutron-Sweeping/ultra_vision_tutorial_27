#include "../include/detector.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <list>

namespace task
{

    std::vector<Armor> Detector::detect(const cv::Mat & bgr_img, bool low_light_fallback){
    // 二值化阈值按输入亮度自适应：
    //   170 —— 正常曝光的视频帧，误检最少（视频用这个）
    //   100 —— vision/picture.jpg 这类整体偏暗的图，灰度最大值只有 160，
    //          用 170 一个轮廓都取不到（图片用这个）
    // 策略：先用 170；只有调用方显式要求（low_light_fallback）且一个装甲板
    // 都没找到时，才退到 100 重试。视频流不开这个开关，行为和原来完全一致。
    auto detect_with_threshold = [this, &bgr_img](int thresh) -> std::vector<Armor>
    {
    // 彩色图转灰度图
    cv::Mat gray_img;
    cv::cvtColor(bgr_img, gray_img, cv::COLOR_BGR2GRAY);

    // 进行二值化
    cv::Mat binary_img;
    cv::threshold(gray_img, binary_img, thresh, 255, cv::THRESH_BINARY);

    // 获取轮廓点
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(binary_img, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);

    // 获取灯条
    std::size_t lightbar_id = 0;
    std::list<task::Lightbar> lightbars;
    for (const auto &contour : contours)
    {
      auto rotated_rect = cv::minAreaRect(contour);
      auto lightbar = Lightbar(rotated_rect, lightbar_id);

      if (!check_geometry(lightbar))
        continue;

      lightbar.color = get_color(bgr_img, contour);
      lightbars.emplace_back(lightbar);
      lightbar_id += 1;
    }

    // 将灯条从左到右排序
    lightbars.sort([](const Lightbar &a, const Lightbar &b)
                   { return a.center.x < b.center.x; });

    // 获取装甲板
    std::vector<task::Armor> armors;

    for (auto left = lightbars.begin(); left != lightbars.end(); left++)
    {
      for (auto right = std::next(left); right != lightbars.end(); right++)
      {
        if (left->color != right->color)continue;
        if (std::abs(left->angle - right->angle) > 0.08)continue;

        auto armor = Armor(*left, *right);
        if (!check_geometry(armor))
          continue;

        armor.pattern = get_pattern(bgr_img, armor);

        armors.emplace_back(armor);
      }
    }

    return armors;
    };

    auto armors = detect_with_threshold(170);
    if (armors.empty() && low_light_fallback)
        armors = detect_with_threshold(100);
    return armors;
    }

    bool Detector::check_geometry(const Lightbar & lightbar){
        auto angle_ok = (lightbar.angle_error * 57.3) < 45; // degree
        auto ratio_ok = lightbar.ratio > 1.5 && lightbar.ratio < 20;
        auto length_ok = lightbar.length > 8;
        return angle_ok && ratio_ok && length_ok;
    }
    bool Detector::check_geometry(const Armor & armor){
        auto ratio_ok = armor.ratio > 1 && armor.ratio < 5;
        auto side_ratio_ok = armor.side_ratio < 1.5;
        auto rectangular_error_ok = (armor.rectangular_error * 57.3) < 25;
        return ratio_ok && side_ratio_ok && rectangular_error_ok;
    }
    Color Detector::get_color(const cv::Mat & bgr_img, const std::vector<cv::Point> & contour){
        int red_sum = 0, blue_sum = 0;

        for (const auto &point : contour)
        {
        red_sum += bgr_img.at<cv::Vec3b>(point)[2];
        blue_sum += bgr_img.at<cv::Vec3b>(point)[0];
        }

        return blue_sum > red_sum ? Color::blue : Color::red;
    }
    cv::Mat Detector::get_pattern(const cv::Mat & bgr_img, const Armor & armor){
        // 延长灯条获得装甲板角点
        // 1.125 = 0.5 * armor_height / lightbar_length = 0.5 * 126mm / 56mm
        auto tl = armor.left.center - armor.left.top2bottom * 1.125;
        auto bl = armor.left.center + armor.left.top2bottom * 1.125;
        auto tr = armor.right.center - armor.right.top2bottom * 1.125;
        auto br = armor.right.center + armor.right.top2bottom * 1.125;

        auto roi_left = std::max<int>(std::min(tl.x, bl.x), 0);
        auto roi_top = std::max<int>(std::min(tl.y, tr.y), 0);
        auto roi_right = std::min<int>(std::max(tr.x, br.x), bgr_img.cols);
        auto roi_bottom = std::min<int>(std::max(bl.y, br.y), bgr_img.rows);
        auto roi_tl = cv::Point(roi_left, roi_top);
        auto roi_br = cv::Point(roi_right, roi_bottom);
        auto roi = cv::Rect(roi_tl, roi_br);

        return bgr_img(roi);
    }

}