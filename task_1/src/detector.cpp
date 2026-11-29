// ============================================================================
// detector.cpp —— 装甲板检测（这部分是老师给的工具，不是作业内容）
//
// 为什么也要写注释：它是 Solver 的上游，理解它才知道 armor.points 从哪来、
// 为什么是"灯条端点"而不是"装甲板外框角点"。
//
// 检测流程（课程里叫"传统视觉识别"，全流程没有一个神经网络）：
//   灰度化 → 二值化 → 找轮廓 → 每个轮廓拟合成旋转矩形 → 按几何规则筛灯条
//   → 灯条按 x 排序 → 两两配对 → 按几何规则筛装甲板 → 抠出装甲板图案
//
// ★ 本次唯一改动的就是"二值化阈值"，见 detect() 开头的注释。
// ============================================================================

#include "../include/detector.hpp"

// 下面这几个 include 是补上的：原代码用了 std::list / std::sort / std::next / std::abs
// 却没显式包含，靠 OpenCV 头文件的"顺带包含"侥幸编过。换环境就可能编译失败。
#include <algorithm>      // std::sort / std::min / std::max
#include <cmath>          // std::abs
#include <iterator>       // std::next（链表的迭代器前进）
#include <list>           // std::list（灯条数量不定，用链表便于排序）

namespace task
{

    // ------------------------------------------------------------------------
    // detect() —— 检测主入口
    //
    // 参数 bgr_img           : 输入图像（BGR 三通道）
    // 参数 low_light_fallback: 【这是我们加的】用 170 一个装甲板都没找到时，
    //                          是否允许退到 100 再试一次。默认 false。
    // 返回                   : 所有符合条件的装甲板（可能 0 个、1 个或多个）
    // ------------------------------------------------------------------------
    std::vector<Armor> Detector::detect(const cv::Mat & bgr_img, bool low_light_fallback){
    // 二值化阈值按输入亮度自适应：
    //   170 —— 正常曝光的视频帧，误检最少（视频用这个）
    //   100 —— vision/picture.jpg 这类整体偏暗的图，灰度最大值只有 160，
    //          用 170 一个轮廓都取不到（图片用这个）
    // 策略：先用 170；只有调用方显式要求（low_light_fallback）且一个装甲板
    // 都没找到时，才退到 100 重试。视频流不开这个开关，行为和原来完全一致。
    //
    // 为什么必须开成"可选"而不是自动回退？
    //   视频里有些帧本来就偏暗（比如第 480/540 帧），170 下检测不到是"正确的失败"；
    //   自动退到 100 会检出十几个误检，解出错误位姿（z 从 0.4 跳到 0.8），
    //   假数据比"没数据"更危险 —— 后面接卡尔曼滤波时会把滤波器带偏。
    //
    // 这里用 lambda 把整段流水线包起来，只是为了能"换个阈值再跑一遍"，
    // 而不是把 50 行代码复制粘贴两份。算法逻辑一行没动。
    auto detect_with_threshold = [this, &bgr_img](int thresh) -> std::vector<Armor>
    {
    // 彩色图转灰度图
    //   灯条是亮的、装甲板底色是暗的，亮度差异足够区分，不需要颜色信息
    //   COLOR_BGR2GRAY 的公式约为 0.114B + 0.587G + 0.299R（人眼对绿色最敏感）
    cv::Mat gray_img;
    cv::cvtColor(bgr_img, gray_img, cv::COLOR_BGR2GRAY);

    // 进行二值化
    //   灰度 > thresh 的像素变 255（白），其余变 0（黑）——灯条变成白色亮块
    //   用固定阈值而不是自适应阈值（Otsu）：Otsu 在亮背景的视频里会把背景也算进来，
    //   实测误检数量会从每帧 2 个涨到十几甚至 33 个
    cv::Mat binary_img;
    cv::threshold(gray_img, binary_img, thresh, 255, cv::THRESH_BINARY);

    // 获取轮廓点
    //   RETR_EXTERNAL : 只取最外层轮廓（白块内部的空洞不管）
    //   CHAIN_APPROX_NONE : 保存轮廓上的每一个像素点（不压缩），后面算颜色要用
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(binary_img, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);

    // 获取灯条
    std::size_t lightbar_id = 0;          // 给每个灯条编号，便于调试时定位
    std::list<task::Lightbar> lightbars;  // 用 list：只做遍历和排序，不需要随机访问
    for (const auto &contour : contours)  // 逐个轮廓检查
    {
      // minAreaRect：把这个轮廓拟合成"最小面积外接旋转矩形"
      //   返回 (中心点, (宽, 高), 旋转角度)。灯条细长，所以拟合出来是窄长条
      auto rotated_rect = cv::minAreaRect(contour);

      // Lightbar 构造函数内部会算好：中心点、上下端点、长宽比、倾角等
      // （定义在 armor.hpp，直接内联写在结构体里）
      auto lightbar = Lightbar(rotated_rect, lightbar_id);

      // 几何筛选：倾角、长宽比、长度三项都要合理，否则不可能是灯条
      // 具体阈值见下面的 check_geometry()
      if (!check_geometry(lightbar))
        continue;                         // 不合格就跳过，看下一个轮廓

      // 判断这根灯条是红方还是蓝方（比较轮廓上红蓝通道的平均亮度）
      lightbar.color = get_color(bgr_img, contour);
      lightbars.emplace_back(lightbar);   // 合格的灯条存进链表
      lightbar_id += 1;                   // 编号自增
    }

    // 将灯条从左到右排序
    //   像素坐标 x 向右增大，所以按 center.x 升序 = 从左到右
    //   ★ 这一步很关键：排序后，任意两个灯条 (i, j) 都满足 left 在 right 左边，
    //     配对时就不用再判断谁左谁右了
    lightbars.sort([](const Lightbar &a, const Lightbar &b)
                   { return a.center.x < b.center.x; });

    // 获取装甲板
    std::vector<task::Armor> armors;

    // 两两配对：O(n²) 暴力组合。n 一般只有几个到十几个，性能不是问题
    for (auto left = lightbars.begin(); left != lightbars.end(); left++)
    {
      // std::next(left) 取"左边灯条的下一个"，保证 right 永远在 left 右边，
      // 避免 (A,B) 和 (B,A) 重复配对
      for (auto right = std::next(left); right != lightbars.end(); right++)
      {
        // 颜色必须一致：一红一蓝不是同一块装甲板
        if (left->color != right->color)continue;

        // 两根灯条必须近似平行：倾角差超过 0.08 弧度（约 4.6°）就不像同一块板
        if (std::abs(left->angle - right->angle) > 0.08)continue;

        // Armor 构造函数内部会算：中心点、4 个角点、宽高比、边长比、直角误差
        auto armor = Armor(*left, *right);

        // 装甲板级别的几何筛选（宽高比、两条灯条长度比、直角误差）
        if (!check_geometry(armor))
          continue;

        // 按装甲板范围抠出图案区域，留着以后做数字识别（识别装甲板编号）
        armor.pattern = get_pattern(bgr_img, armor);

        armors.emplace_back(armor);        // 合格的装甲板存进结果
      }
    }

    return armors;                         // 返回这一轮的检测结果
    };

    // 先按视频用的阈值 170 找一遍
    auto armors = detect_with_threshold(170);

    // 只有"调用方明确要求"（单张图片模式）且"啥都没找到"时，才用 100 再试一次
    // ★ 注意顺序：armors.empty() 在前，短路求值保证不需要回退时不会多跑一遍
    if (armors.empty() && low_light_fallback)
        armors = detect_with_threshold(100);

    return armors;
    }

    // ------------------------------------------------------------------------
    // check_geometry(灯条) —— 判断一个旋转矩形像不像"灯条"
    //
    // 灯条的物理特征：
    //   ① 竖直（视频里相机基本水平，灯条接近垂直）→ 倾角和 90° 的偏差要小
    //   ② 细长 → 长宽比大（典型值 5~15）
    //   ③ 有一定长度 → 太小的都是噪点
    // ------------------------------------------------------------------------
    bool Detector::check_geometry(const Lightbar & lightbar){
        // angle_error 是"倾角与竖直方向(90°)的偏差"，单位弧度
        // × 57.3 就是弧度转角度（180/π ≈ 57.2958，这里用近似值）
        // 偏差小于 45° 就算"大致竖直"——阈值给得很宽松，靠后续装甲板级的检查兜底
        auto angle_ok = (lightbar.angle_error * 57.3) < 45; // degree

        // 长宽比要在 1.5~20 之间：太接近正方形(≈1)不是灯条，
        // 太细长(>20)多半是墙缝、桌沿之类的细线
        auto ratio_ok = lightbar.ratio > 1.5 && lightbar.ratio < 20;

        // 长度至少 8 像素：过滤掉小的噪点块
        auto length_ok = lightbar.length > 8;

        // 三个条件都满足才算灯条（短路与：任一为假立即返回 false）
        return angle_ok && ratio_ok && length_ok;
    }

    // ------------------------------------------------------------------------
    // check_geometry(装甲板) —— 判断"两根灯条的组合"像不像"装甲板"
    //
    // 装甲板的物理特征：
    //   ① 两块灯条之间隔着一块 135mm 的板子，所以"灯条间距 / 灯条长度"约 2.4
    //   ② 左右两根灯条长度应该差不多
    //   ③ 灯条和"两灯条中点连线"应该互相垂直（板子是矩形）
    // ------------------------------------------------------------------------
    bool Detector::check_geometry(const Armor & armor){
        // ratio = 两灯条中点连线的长度 / 较长灯条的长度
        //   装甲板：135mm / 56mm ≈ 2.4，小装甲板也在这个量级，取 1~5 的宽容区间
        auto ratio_ok = armor.ratio > 1 && armor.ratio < 5;

        // side_ratio = 长灯条长度 / 短灯条长度，要求 < 1.5
        //   两边差太多说明配对错了（比如一个灯条配到了远处的另一个）
        auto side_ratio_ok = armor.side_ratio < 1.5;

        // rectangular_error = 灯条方向与中点连线方向的夹角和 90° 的偏差
        //   × 57.3 转成角度，要求小于 25°（透视会让矩形看起来不是直角，所以不能卡太死）
        auto rectangular_error_ok = (armor.rectangular_error * 57.3) < 25;

        return ratio_ok && side_ratio_ok && rectangular_error_ok;
    }

    // ------------------------------------------------------------------------
    // get_color() —— 判断灯条是红方还是蓝方
    //
    // 思路：把轮廓上所有像素的红色分量、蓝色分量分别累加，谁大就算谁。
    //   OpenCV 的 Vec3b 存的是 BGR 顺序：下标 0=B，1=G，2=R
    //   所以 [2] 是红色通道，[0] 是蓝色通道
    // ------------------------------------------------------------------------
    Color Detector::get_color(const cv::Mat & bgr_img, const std::vector<cv::Point> & contour){
        int red_sum = 0, blue_sum = 0;      // 红/蓝通道的亮度累加值

        // 遍历轮廓上的每个像素点（这就是前面用 CHAIN_APPROX_NONE 的原因：
        // 点越密，颜色统计越准）
        for (const auto &point : contour)
        {
        red_sum += bgr_img.at<cv::Vec3b>(point)[2];    // 累加红色分量
        blue_sum += bgr_img.at<cv::Vec3b>(point)[0];   // 累加蓝色分量
        }

        // 蓝色总和更大就是蓝方，否则红方
        // ★ 这里没有"紫色"分支 —— 虽然 Color 枚举里有 purple，但这个简单实现不会返回它，
        //   以后要识别紫色装甲板需要再加判据
        return blue_sum > red_sum ? Color::blue : Color::red;
    }

    // ------------------------------------------------------------------------
    // get_pattern() —— 把装甲板区域抠出来（留着做数字识别用）
    //
    // 为什么需要"延长灯条"？
    //   armor.points 是灯条的上下端点，只覆盖了灯条那 56mm 的高度；
    //   而完整装甲板高约 126mm，上下各超出灯条 35mm。
    //   所以要把灯条沿自身方向向外延长，才能圈住整块板子。
    //   1.125 = 0.5 × 126mm / 56mm —— 即"半个板高是灯条长度的 1.125 倍"
    //
    //   ★ 注意：这一段的延长只是为了"抠图取样"，和 solvePnP 用的 object_points
    //     完全是两件事。PnP 用灯条端点（56mm）才是对的。
    // ------------------------------------------------------------------------
    cv::Mat Detector::get_pattern(const cv::Mat & bgr_img, const Armor & armor){
        // 延长灯条获得装甲板角点
        // 1.125 = 0.5 * armor_height / lightbar_length = 0.5 * 126mm / 56mm
        // top2bottom 是"从上端点到下端点的向量"，乘以 1.125 就是延长到装甲板边缘
        //   tl: top-left     灯条中心往"上"延 1.125 倍 → 装甲板左上角
        //   bl: bottom-left  往下延 → 左下角
        //   tr / br 同理（右灯条）
        auto tl = armor.left.center - armor.left.top2bottom * 1.125;
        auto bl = armor.left.center + armor.left.top2bottom * 1.125;
        auto tr = armor.right.center - armor.right.top2bottom * 1.125;
        auto br = armor.right.center + armor.right.top2bottom * 1.125;

        // 由 4 个角点求出矩形 ROI 的边界
        //   std::min(tl.x, bl.x) 取左边的 x（因为左灯条可能略微倾斜，两个点 x 不一定相同）
        //   std::max<int>(..., 0)         防止坐标变成负数（越界访问会崩）
        //   std::min<int>(..., bgr_img.cols) 防止超出图像右边界
        auto roi_left = std::max<int>(std::min(tl.x, bl.x), 0);
        auto roi_top = std::max<int>(std::min(tl.y, tr.y), 0);
        auto roi_right = std::min<int>(std::max(tr.x, br.x), bgr_img.cols);
        auto roi_bottom = std::min<int>(std::max(bl.y, br.y), bgr_img.rows);
        auto roi_tl = cv::Point(roi_left, roi_top);       // ROI 左上角
        auto roi_br = cv::Point(roi_right, roi_bottom);   // ROI 右下角
        auto roi = cv::Rect(roi_tl, roi_br);              // 用两个点构造矩形

        // 从原图里切出这块矩形并返回
        // ★ 注意：这里返回的是"原图的浅拷贝（视图）"，没有真正复制像素，
        //   所以如果原图被释放，这个 pattern 就悬空了。当前用法（同一帧内使用）没问题。
        return bgr_img(roi);
    }

}
