#include "../include/solver.hpp"

#include <cmath>
#include <iostream>

namespace task
{
    //  这个函数调用cv::solvePnP，用装甲板 4 个角点的 3D 坐标和图像上的 2D 像素
    //  解出相机到装甲板的平移向量 t_vec 和旋转向量 r_vec。
    bool Solver::solve(const std::vector<cv::Point3f> & obj_points, const std::vector<cv::Point2f> & armor_points)
    {
        if (obj_points.size() != armor_points.size() || obj_points.size() < 4)
        {
            std::cerr << "[Solver] 点数量不匹配或不足 4 个!" << std::endl;
            return false;
        }

        //  第一个参数可以是 std::vector<cv::Point3f>，此处传 cv::Mat 更通用；
        //  这里直接传 vector，OpenCV 会自动转换。
        r_vec = cv::Mat();
        t_vec = cv::Mat();
        bool ok = cv::solvePnP(obj_points, armor_points, camera_matrix, distort_coeffs,
                               r_vec, t_vec, false, cv::SOLVEPNP_ITERATIVE);
        if (!ok || r_vec.empty() || t_vec.empty())
        {
            std::cerr << "[Solver] solvePnP failed!" << std::endl;
            return false;
        }

        double x, y, z;
        x = t_vec.at<double>(0, 0);
        y = t_vec.at<double>(1, 0);
        z = t_vec.at<double>(2, 0);
        six_dofs.position = cv::Vec3d(x, y, z);
        return true;
    }

    //  旋转向量 -> 旋转矩阵：cv::Rodrigues 可以把 3x1 的旋转向量转成 3x3 的旋转矩阵
    bool Solver::vec2mat(const cv::Mat & rvec)
    {
        if (rvec.empty() || rvec.total() != 3)
        {
            std::cerr << "[Solver] R'Vector error!" << std::endl;
            return false;
        }
        cv::Rodrigues(rvec, r_mat);
        if (r_mat.empty() || r_mat.rows != 3 || r_mat.cols != 3)
        {
            std::cerr << "[Solver] Rodrigues failed!" << std::endl;
            return false;
        }
        return true;
    }

    //  旋转矩阵 -> 欧拉角
    //  以 R = Rz(yaw) * Ry(pitch) * Rx(roll) 展开为例：
    //      R = | cy*cp   cy*sp*sr - sy*cr   cy*sp*cr + sy*sr |
    //          | sy*cp   sy*sp*sr + cy*cr   sy*sp*cr - cy*sr |
    //          | -sp     cp*sr              cp*cr            |
    //  于是有：
    //      pitch = asin(-R(2,0))
    //      yaw   = atan2(R(1,0), R(0,0))
    //      roll  = atan2(R(2,1), R(2,2))
    bool Solver::mat2euler(const cv::Mat & Rmat)
    {
        if (Rmat.empty() || Rmat.rows != 3 || Rmat.cols != 3)
        {
            std::cerr << "[Solver] R'Mat error" << std::endl;
            return false;
        }

        //  保证是 double 类型，避免 at<double> 断言失败
        cv::Mat rmat;
        Rmat.convertTo(rmat, CV_64F);

        double roll, pitch, yaw;
        // clamp 一下，防止浮点误差让 asin 的参数越界得到 nan
        double sin_pitch = -rmat.at<double>(2, 0);
        sin_pitch = std::max(-1.0, std::min(1.0, sin_pitch));
        pitch = std::asin(sin_pitch);

        if (std::abs(sin_pitch) > 0.99999)
        {
            //  万向锁：pitch = ±90°，此时 yaw 和 roll 无法分别求出，这里把 roll 归零
            yaw = 0.0;
            roll = std::atan2(-rmat.at<double>(0, 1), rmat.at<double>(1, 1));
        }
        else
        {
            yaw = std::atan2(rmat.at<double>(1, 0), rmat.at<double>(0, 0));
            roll = std::atan2(rmat.at<double>(2, 1), rmat.at<double>(2, 2));
        }

        six_dofs.euler = cv::Vec3d(yaw * RAD2DEG, pitch * RAD2DEG, roll * RAD2DEG);
        return true;
    }

    //  把上面两步串起来：r_vec -> r_mat -> euler
    bool Solver::vec2euler()
    {
        if (!vec2mat(r_vec))
            return false;
        return mat2euler(r_mat);
    }
}
