// ============================================================================
// solver.cpp —— Task_1 的核心实现
//
// 这个文件把"检测出来的 4 个像素点"变成"装甲板的 6 个自由度位姿"。
//
// 整体数据流：
//   4 个 3D 点 + 4 个 2D 点
//        │ cv::solvePnP
//        ▼
//   r_vec(旋转向量, 3x1)  +  t_vec(平移向量, 3x1)
//        │ cv::Rodrigues
//        ▼
//   r_mat(旋转矩阵, 3x3)  ── 反三角函数 ──▶  yaw / pitch / roll
//
// 为什么要绕这么一圈？因为 solvePnP 只能吐"旋转向量"，人看不懂；
// 欧拉角人能看懂，但没法直接参与优化。所以中间必须经过旋转矩阵做桥梁。
// ============================================================================

#include "../include/solver.hpp"   // 自己的头文件：Solver 类声明、相机内参、object_points

#include <cmath>                   // std::asin / std::atan2 / std::abs：算欧拉角要用反三角函数
#include <iostream>                // std::cerr：出错时往标准错误流打印，不影响 stdout 的正常输出

namespace task                     // 必须和头文件里声明的命名空间一致，否则就成了另一个类
{
    // ------------------------------------------------------------------------
    // solve()：解算位姿的第一步 —— 调用 solvePnP
    //
    // 参数 obj_points  ：装甲板 4 个角点在"装甲板自己的坐标系"下的 3D 坐标，单位米
    //                    （就是 solver.hpp 里的 object_points）
    // 参数 armor_points：同样这 4 个角点在图像上的 2D 像素坐标（armor.points）
    //                    ★ 两个 vector 的顺序必须一一对应，错一个点，解出来的姿态就全错
    //
    // 返回值：true = 解算成功，成员 r_vec / t_vec / six_dofs.position 已填好
    // ------------------------------------------------------------------------
    bool Solver::solve(const std::vector<cv::Point3f> & obj_points, const std::vector<cv::Point2f> & armor_points)
    {
        // 防御性检查：solvePnP 要求两组点数量相同，且至少要 4 个点
        //   1 个点提供 2 个方程（u 和 v）；6 个未知量（3 个旋转 + 3 个平移）至少需要 3 个点，
        //   但 3 点时解不稳定，所以工程上都用 4 个角点（8 个方程，冗余 2 个用于抗噪）
        if (obj_points.size() != armor_points.size() || obj_points.size() < 4)
        {
            std::cerr << "[Solver] 点数量不匹配或不足 4 个!" << std::endl;   // 告诉调用者哪里错了
            return false;                                                    // 失败返回，别继续往下算
        }

        // 先把成员变量清空：万一上一次解算成功、这一次失败，残留的旧值会造成"看起来成功了"的假象
        r_vec = cv::Mat();   // 旋转向量：3x1 双精度矩阵，方向=旋转轴、模长=旋转角(弧度)
        t_vec = cv::Mat();   // 平移向量：3x1 双精度矩阵，单位米，就是装甲板在相机坐标系下的位置

        // 核心一行：OpenCV 的 PnP 解算
        //   参数 1: 3D 物体点（就是 object_points）
        //   参数 2: 2D 图像点（就是 armor.points）
        //   参数 3: 相机内参矩阵 K（焦距 fx/fy、主点 cx/cy，单位像素）
        //   参数 4: 畸变系数 D —— 镜头有桶形/枕形畸变，OpenCV 会先按它把像素点"拉直"再解
        //   参数 5,6: 输出 r_vec(旋转向量) 和 t_vec(平移向量)
        //   参数 7: useExtrinsicGuess = false —— 不提供初值，让算法自己找起点
        //   参数 8: 求解方法 SOLVEPNP_ITERATIVE —— 迭代最小化重投影误差；
        //           平面目标（装甲板就是平面）也可以用 SOLVEPNP_IPPE，稳定性略有不同
        bool ok = cv::solvePnP(obj_points, armor_points, camera_matrix, distort_coeffs,
                               r_vec, t_vec, false, cv::SOLVEPNP_ITERATIVE);

        // 检查是否真的解出来了：既看返回值，也看输出矩阵是否为空
        // （OpenCV 不同版本对失败的处理不一致，双保险更稳）
        if (!ok || r_vec.empty() || t_vec.empty())
        {
            std::cerr << "[Solver] solvePnP failed!" << std::endl;
            return false;
        }

        // 从 t_vec 里取出 x / y / z 三个分量
        //   at<double>(行, 列)：按元素访问，t_vec 是列向量，所以列号固定为 0
        //   注意：这里是 "相机坐标系" 下的坐标，不是世界坐标系
        //     x 向右为正、y 向下为正、z 向前（指向场景）为正
        double x, y, z;
        x = t_vec.at<double>(0, 0);   // 横向偏移：0 表示装甲板在光轴左右正中间
        y = t_vec.at<double>(1, 0);   // 纵向偏移：0 表示装甲板在光轴上下正中间
        z = t_vec.at<double>(2, 0);   // 距离：这就是我们最关心的"多远"，单位米

        // 打包进 6 自由度结构体的位置字段（欧拉角部分要等 vec2euler 才填）
        six_dofs.position = cv::Vec3d(x, y, z);   // Vec3d = 3 个 double 的小向量，方便整体取值

        return true;   // 成功
    }

    // ------------------------------------------------------------------------
    // vec2mat()：把旋转向量（轴角）转成旋转矩阵
    //
    // 为什么需要：r_vec 只有 3 个数，但它的方向是旋转轴、模长是角度，人没法直接读；
    //             而且后续要提取欧拉角，必须得有 3x3 矩阵的元素才行。
    // ------------------------------------------------------------------------
    bool Solver::vec2mat(const cv::Mat & rvec)
    {
        // 判空 + 判长度：旋转向量必须是 3 个数，否则 Rodrigues 会抛异常
        if (rvec.empty() || rvec.total() != 3)
        {
            std::cerr << "[Solver] R'Vector error!" << std::endl;
            return false;
        }

        // cv::Rodrigues：旋转向量 <-> 旋转矩阵 的双向转换
        //   输入 3x1（或 1x3）的旋转向量 → 输出 3x3 的旋转矩阵
        //   反过来传 3x3 矩阵进去，它也能转回旋转向量（我们这个函数只用正向）
        //   数学上：R = I + sinθ·[k]× + (1−cosθ)·[k]×²   （k 是单位旋转轴，θ 是角度）
        //   转出来的 R 一定满足 RᵀR = I 且 det(R) = +1
        cv::Rodrigues(rvec, r_mat);

        // 再次检查输出：理论上不会失败，但空矩阵/尺寸不对会让后面的 at<>() 直接崩溃
        if (r_mat.empty() || r_mat.rows != 3 || r_mat.cols != 3)
        {
            std::cerr << "[Solver] Rodrigues failed!" << std::endl;
            return false;
        }

        return true;   // r_mat 已就绪，可以进入下一步
    }

    // ------------------------------------------------------------------------
    // mat2euler()：从旋转矩阵里反解出三个欧拉角
    //
    // 前提约定：R = Rz(yaw) · Ry(pitch) · Rx(roll)
    //   即：先绕物体自身 z 轴转 roll，再绕 y 转 pitch，最后绕 z 转 yaw（从右往左施加）
    //   展开后（cy=cos yaw, sp=sin pitch, sr=sin roll，以此类推）：
    //
    //       R = | cy·cp   cy·sp·sr − sy·cr   cy·sp·cr + sy·sr |
    //           | sy·cp   sy·sp·sr + cy·cr   sy·sp·cr − cy·sr |
    //           | −sp     cp·sr              cp·cr            |
    //
    //   于是挑"只含一个未知量"的元素来反解：
    //       R(2,0) = −sin(pitch)          → pitch = asin(−R(2,0))
    //       R(1,0), R(0,0) = sy·cp, cy·cp → yaw   = atan2(R(1,0), R(0,0))   （cp 约掉了）
    //       R(2,1), R(2,2) = cp·sr, cp·cr → roll  = atan2(R(2,1), R(2,2))   （cp 约掉了）
    //
    //   为什么用 atan2 而不是 asin/acos？
    //     atan2(y, x) 会同时看两个元素的符号，能把角度还原到 (−180°, 180°] 的完整范围；
    //     asin 只能给出 [−90°, 90°]，±180° 附近会丢象限。
    // ------------------------------------------------------------------------
    bool Solver::mat2euler(const cv::Mat & Rmat)
    {
        // 判空 + 判尺寸：必须是 3x3，否则 at<double>(2,2) 这类访问会越界
        if (Rmat.empty() || Rmat.rows != 3 || Rmat.cols != 3)
        {
            std::cerr << "[Solver] R'Mat error" << std::endl;
            return false;
        }

        // 统一转成双精度：solvePnP / Rodrigues 有时给出 CV_32F（单精度），
        // 此时 at<double>() 会触发断言崩溃，所以这里先转换一份
        cv::Mat rmat;
        Rmat.convertTo(rmat, CV_64F);   // CV_64F = 双精度浮点，每个元素 8 字节

        // 三个角先声明；下面按公式分别赋值
        double roll, pitch, yaw;

        // pitch 的分子：−R(2,0)。理论上取值在 [−1, 1]，但浮点误差可能算成 1.0000001，
        // 那样 asin 会返回 nan，后面整个画面都显示 nan，所以必须夹紧
        double sin_pitch = -rmat.at<double>(2, 0);              // 取 R 的第 3 行第 1 列并取反
        sin_pitch = std::max(-1.0, std::min(1.0, sin_pitch));   // 夹到 [−1, 1] 区间内
        pitch = std::asin(sin_pitch);                           // 反解 pitch（单位：弧度）

        // 万向锁判断：|sin(pitch)| ≈ 1 说明 pitch = ±90°，
        // 此时 cos(pitch) = 0，yaw 和 roll 的公式分子分母同时趋近 0，两个角无法分离
        if (std::abs(sin_pitch) > 0.99999)
        {
            // 万向锁状态下的处理：把两个角合并成一个（这里约定全部算给 roll，yaw 置 0）
            yaw = 0.0;
            roll = std::atan2(-rmat.at<double>(0, 1), rmat.at<double>(1, 1));
        }
        else
        {
            // 正常情况：分别用 atan2 解出 yaw 和 roll
            yaw = std::atan2(rmat.at<double>(1, 0), rmat.at<double>(0, 0));   // 反解 yaw
            roll = std::atan2(rmat.at<double>(2, 1), rmat.at<double>(2, 2));  // 反解 roll
        }

        // 弧度转角度（乘 RAD2DEG = 180/π），并打包进结构体
        // ★ 注意 SixDofs.euler 里存的是"度"，不是弧度，打印时直接 fmt 出来就是度
        six_dofs.euler = cv::Vec3d(yaw * RAD2DEG, pitch * RAD2DEG, roll * RAD2DEG);

        return true;   // 三个角都算好了
    }

    // ------------------------------------------------------------------------
    // vec2euler()：便捷入口，把上面两步串起来
    //   r_vec --vec2mat--> r_mat --mat2euler--> euler
    // 之所以单独提供这个函数：大部分调用者只关心最终角度，不想手动分两步；
    // 而拆开的两个函数又便于单独测试（比如只验 mat2euler 的公式）。
    // ------------------------------------------------------------------------
    bool Solver::vec2euler()
    {
        // 短路求值：如果 vec2mat 失败，后面的 mat2euler 根本不会执行，
        // 避免拿一个空矩阵去算欧拉角
        if (!vec2mat(r_vec))
            return false;

        // 第一步成功才继续第二步；返回值直接就是最终结果
        return mat2euler(r_mat);
    }
}
