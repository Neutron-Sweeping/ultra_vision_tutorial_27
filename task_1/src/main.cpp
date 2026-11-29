#include <algorithm>
#include <cctype>
#include <iostream>
#include <string>

#include "../include/detector.hpp"
#include "../include/solver.hpp"
#include "../include/img_tools.hpp"
#include "fmt/core.h"

namespace
{
//  根据后缀判断输入是单张图片还是视频
bool is_image_file(const std::string & path)
{
    static const std::vector<std::string> exts = {".jpg", ".jpeg", ".png", ".bmp"};
    auto dot = path.find_last_of('.');
    if (dot == std::string::npos)
        return false;
    std::string ext = path.substr(dot);
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return std::find(exts.begin(), exts.end(), ext) != exts.end();
}
}  // namespace

int main(int argc, char **argv)
{
    //  默认用图片跑通流程，传参可以换成视频：./task_1 ../vision/video.avi
    const std::string source = (argc > 1) ? argv[1] : "vision/picture.jpg";
    const bool single_shot = is_image_file(source);

    cv::Mat img;
    cv::VideoCapture cap;
    if (single_shot)
    {
        img = cv::imread(source);
        if (img.empty())
        {
            std::cerr << "[main] 无法读取图片: " << source << std::endl;
            return -1;
        }
    }
    else
    {
        cap.open(source);
        if (!cap.isOpened())
        {
            std::cerr << "[main] 无法打开视频: " << source << std::endl;
            return -1;
        }
    }

    task::Detector detector;
    task::Solver solver;

    while (true)
    {
        if (!single_shot)
        {
            cap >> img;
            if (img.empty())
                break;
        }

        // 单张图片多半是静态调试用图，亮度可能偏低，允许它回退到低阈值
        auto armors = detector.detect(img, single_shot);

        if (!armors.empty())
        {
            auto armor = armors.front();

            //  从这里开始就是你要完成的部分，详见solver.cpp和solver.hpp
            //  简述：
            //  1.你需要先定义一个Solver。
            //  2.然后按照pnp解算、向量变换为矩阵、反三角函数得到欧拉角。
            //  3.得到含两个Vec3d的6自由度数据结构体。
            //  4.可视化x, y, z, yaw, pitch, roll和识别出的armor
            if (solver.solve(task::object_points, armor.points))
            {
                if (solver.vec2euler())
                {
                    const task::SixDofs dofs = solver.get6dof();

                    //  位置和欧拉角分两行画到画面上
                    tool::draw_text(img,
                                    fmt::format("XYZ( m ): x{: .3f} y{: .3f} z{: .3f}",
                                                dofs.position[0], dofs.position[1], dofs.position[2]),
                                    cv::Point(10, 30));
                    tool::draw_text(img,
                                    fmt::format("Euler:  yaw{: .2f} pitch{: .2f} roll{: .2f}",
                                                dofs.euler[0], dofs.euler[1], dofs.euler[2]),
                                    cv::Point(10, 70));

                    //  顺手打到终端，方便没有显示器时核对数据
                    std::cout << fmt::format(
                                     "x={: .3f} y={: .3f} z={: .3f} | yaw={: .2f} pitch={: .2f} roll={: .2f}",
                                     dofs.position[0], dofs.position[1], dofs.position[2],
                                     dofs.euler[0], dofs.euler[1], dofs.euler[2])
                              << std::endl;

                    //  画装甲板角点 + 缩放 + 显示
                    tool::draw_gui(img, armor.points);
                }
            }
        }

        int key = cv::waitKey(single_shot ? 0 : 15);
        if (key == 'q')
            break;
        if (single_shot)
            break;
    }

    return 0;
}
