// ============================================================================
// main.cpp —— 整个程序的入口，负责"把各个模块串起来"
//
// 它自己不做算法，只干四件事：
//   1. 决定输入是"单张图片"还是"视频流"
//   2. 反复取帧 → 调 Detector 检测装甲板
//   3. 检测到了就调 Solver 解算位姿（这次作业的核心）
//   4. 把数值画到画面上显示 / 打到终端
//
// 编译后运行方式：
//   ./task_1                      默认跑 vision/picture.jpg
//   ./task_1 vision/video.avi     跑视频（参数写什么就跑什么）
// ============================================================================

#include <algorithm>                          // std::transform / std::find：判断文件后缀要用
#include <cctype>                             // std::tolower：把后缀转小写，兼容 .JPG 这种写法
#include <iostream>                           // std::cerr：文件打不开时的错误提示
#include <string>                             // std::string：存输入路径

#include "../include/detector.hpp"            // Detector 类：负责"找装甲板"
#include "../include/solver.hpp"              // Solver 类 + object_points：负责"算位姿"
#include "../include/img_tools.hpp"           // tool::draw_text / draw_armor：负责"画图"
#include "fmt/core.h"                         // fmt::format：C++ 的格式化字符串，比 printf 安全

// 匿名命名空间：里面的函数只在本文件可见，避免和别的文件里的同名函数冲突
namespace
{
// ----------------------------------------------------------------------------
// is_image_file()：根据文件后缀判断输入是"单张图片"还是"视频"
//
// 为什么要判断：图片要 imread + waitKey(0)（停在那一帧等按键），
//               视频要 VideoCapture + waitKey(15)（连续播放）
// ----------------------------------------------------------------------------
bool is_image_file(const std::string & path)
{
    // 支持的图片后缀列表（静态常量，只初始化一次，不用每次调用都构造）
    static const std::vector<std::string> exts = {".jpg", ".jpeg", ".png", ".bmp"};

    // 找最后一个 '.' 的位置：从 “vision/video.avi” 里定位后缀的起点
    auto dot = path.find_last_of('.');
    if (dot == std::string::npos)          // npos = 没找到，说明根本没有后缀
        return false;                      // 没后缀就当视频处理

    // 截取从 '.' 开始到最后的内容，得到 “.avi” / “.JPG” 这样的后缀
    std::string ext = path.substr(dot);

    // 逐字符转小写，让 “.JPG” 和 “.jpg” 都能被识别
    // 第三个参数是输出迭代器，这里原地覆盖回 ext；lambda 里的 unsigned char 防止负数传入 UB
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

    // 在图片后缀列表里查找：找到就说明是图片，没找到就是视频
    return std::find(exts.begin(), exts.end(), ext) != exts.end();
}
}  // namespace

// ----------------------------------------------------------------------------
// main()：程序入口
//   argc / argv：命令行参数个数和内容
//   argv[1] 就是用户在终端里跟在程序后面的那个路径
// ----------------------------------------------------------------------------
int main(int argc, char **argv)
{
    // 有参数就用参数，没有参数就用默认的图片路径
    // 三目运算符：argc > 1 说明用户传了参数
    const std::string source = (argc > 1) ? argv[1] : "vision/picture.jpg";

    // 判断是图片还是视频，后面好几处都要根据这个标志走不同分支
    const bool single_shot = is_image_file(source);

    cv::Mat img;              // 当前这一帧图像（BGR 三通道）
    cv::VideoCapture cap;     // 视频读取对象，图片模式下用不到

    if (single_shot)
    {
        // ---- 图片模式：一次性读入整张图 ----
        img = cv::imread(source);          // 读文件，失败时返回空矩阵
        if (img.empty())                   // 判断是否读取成功
        {
            std::cerr << "[main] 无法读取图片: " << source << std::endl;
            return -1;                     // 返回非 0 表示异常退出
        }
    }
    else
    {
        // ---- 视频模式：打开视频流，后面逐帧读取 ----
        cap.open(source);                  // 打开视频文件（也可以是摄像头编号 0）
        if (!cap.isOpened())               // 打开失败通常是路径错或编码不支持
        {
            std::cerr << "[main] 无法打开视频: " << source << std::endl;
            return -1;
        }
    }

    task::Detector detector;   // 检测器对象：放在循环外面，避免每帧都重新构造
    task::Solver solver;       // 解算器对象：同上，成员变量会复用

    // 主循环：视频模式下一直跑到帧读不出来为止；图片模式下跑一次就 break
    while (true)
    {
        if (!single_shot)
        {
            cap >> img;                    // 从视频流里取下一帧，存到 img
            if (img.empty())               // 读到末尾时 img 为空
                break;                     // 退出循环
        }

        // 检测：返回所有找到的装甲板（可能 0 个、1 个或多个）
        //   第二个参数是"暗图回退开关"：单张图片时才打开
        //   因为 picture.jpg 整体太暗（灰度最大值只有 160），固定阈值 170 会一个轮廓都取不到；
        //   而视频流不能开这个开关，否则背景里的杂光会被误检成装甲板
        auto armors = detector.detect(img, single_shot);

        if (!armors.empty())               // 只有检测到东西才谈得上解算
        {
            auto armor = armors.front();   // 取第一个候选；实际工程里会做筛选（比如取面积最大的）

            // 从这里开始就是作业要求的部分：
            //   1. 定义 Solver（已在循环外定义）
            //   2. PnP 解算 → 旋转向量转矩阵 → 反三角函数得到欧拉角
            //   3. 得到含两个 Vec3d 的 6 自由度结构体
            //   4. 把 x, y, z, yaw, pitch, roll 和识别出的装甲板都画出来

            // 第一步：解算。传进去的是"3D 参考点"和"检测到的 2D 点"
            //   object_points 是编译期就定好的常量（装甲板真实尺寸）
            //   armor.points 是这一帧检测出来的 4 个灯条端点
            if (solver.solve(task::object_points, armor.points))
            {
                // 第二步：把旋转向量转成旋转矩阵，再反解出欧拉角
                //   只有上一步成功才继续，否则拿空矩阵去算会崩
                if (solver.vec2euler())
                {
                    // 取出 6 自由度结果：position = (x,y,z) 米；euler = (yaw,pitch,roll) 度
                    const task::SixDofs dofs = solver.get6dof();

                    // ---- 第一行：位置，单位米，保留 3 位小数 ----
                    // fmt 的格式串里 “{: .3f}” 表示"带符号的固定 3 位小数"，
                    // 前面留空格是为了让正负数对齐，数字跳动时不会左右抖
                    tool::draw_text(img,
                                    fmt::format("XYZ( m ): x{: .3f} y{: .3f} z{: .3f}",
                                                dofs.position[0], dofs.position[1], dofs.position[2]),
                                    cv::Point(10, 30));   // 左上角坐标：x=10, y=30（注意 y 向下为正）

                    // ---- 第二行：欧拉角，单位度，保留 2 位小数 ----
                    tool::draw_text(img,
                                    fmt::format("Euler:  yaw{: .2f} pitch{: .2f} roll{: .2f}",
                                                dofs.euler[0], dofs.euler[1], dofs.euler[2]),
                                    cv::Point(10, 70));   // 画在第一行下面

                    // ---- 同时打到终端 ----
                    // 没有显示器、或者要复制数值对比时特别有用；
                    // std::endl 会刷新缓冲区，即使程序被 timeout 杀掉也不会丢输出
                    std::cout << fmt::format(
                                     "x={: .3f} y={: .3f} z={: .3f} | yaw={: .2f} pitch={: .2f} roll={: .2f}",
                                     dofs.position[0], dofs.position[1], dofs.position[2],
                                     dofs.euler[0], dofs.euler[1], dofs.euler[2])
                              << std::endl;

                    // ---- 最后统一显示 ----
                    // 注意：这里必须放在最后调用，因为 draw_gui 内部会把图像缩小一半
                    //       如果先调它再画第二行文字，文字就会被缩到错误的位置
                    tool::draw_gui(img, armor.points);   // 画装甲板四边形 + 缩小 50% + imshow
                }
            }
        }

        // 等待按键：这一步同时承担"刷新窗口"和"控制帧率"两个职责
        //   图片模式：waitKey(0) = 无限等待，用户按任意键才继续（方便看结果）
        //   视频模式：waitKey(15) = 每帧等 15 毫秒，相当于最高约 66 fps
        int key = cv::waitKey(single_shot ? 0 : 15);

        // 按 'q' 退出（key 是按键的 ASCII 码）
        if (key == 'q')
            break;

        // 图片模式看完一帧就结束，否则会拿同一张图无限循环
        if (single_shot)
            break;
    }

    return 0;   // 正常退出
}
