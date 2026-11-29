// ============================================================================
// solver.hpp —— Solver 类的"说明书"（声明部分）
//
// 这个头文件不写算法，只规定三件事：
//   1. 相机和装甲板的物理参数（内参、畸变、尺寸）
//   2. 解算需要的"标准答案形状"（object_points：装甲板 4 个角点的 3D 坐标）
//   3. Solver 类对外提供哪些方法、每个方法收什么、返回什么
//
// 具体实现全在 solver.cpp 里 —— 这就是 .hpp（声明）/ .cpp（实现）的分工。
// 任何想用 Solver 的文件，只要 #include 这个头文件就够了。
// ============================================================================

#ifndef SOLVER_HPP      // 头文件保护开始：如果 SOLVER_HPP 没被定义过
#define SOLVER_HPP      // 就定义它，这样第二次被 include 时下面的内容会被跳过

#include <vector>                    // std::vector：存 4 个角点
#include <opencv2/opencv.hpp>        // OpenCV 全量头文件：cv::Mat / cv::Vec3d / cv::Point3f / CV_PI

namespace task                       // 命名空间：避免和别人的 Solver 重名
{

// ----------------------------------------------------------------------------
// 相机内参矩阵 K（3x3），单位：像素
//
//   [ fx   0   cx ]     fx, fy : x / y 方向的焦距，单位是像素
//   [ 0   fy   cy ]     cx, cy : 主点（光轴与成像平面的交点），一般接近图像中心
//   [ 0    0    1 ]
//
// 这里的数值来自相机标定。物理含义：在 1 米远处、垂直于光轴、1 米宽的物体，
// 会占据 fx 个像素宽。图像分辨率是 1280x1024，所以主点接近 (640, 512)。
// ----------------------------------------------------------------------------
static const cv::Mat camera_matrix =
    (cv::Mat_<double>(3, 3) <<  1286.307063384126 , 0                  , 645.34450819155256, 
                                0                 , 1288.1400736562441 , 483.6163720308021 , 
                                0                 , 0                  , 1                   );

// ----------------------------------------------------------------------------
// 镜头畸变系数（1x5），对应 OpenCV 的 (k1, k2, p1, p2, k3)
//   k1, k2, k3 : 径向畸变（镜头边缘的桶形/枕形弯曲）
//   p1, p2     : 切向畸变（镜头和成像平面不平行造成的偏移）
// 数值为负表示桶形畸变。solvePnP 会先用这 5 个数把像素点"拉直"，再参与解算。
// ----------------------------------------------------------------------------
static const cv::Mat distort_coeffs =
    (cv::Mat_<double>(1, 5) << -0.47562935060124745, 0.21831745829617311, 0.0004957613589406044, -0.00034617769548693592, 0);

static const double LIGHTBAR_LENGTH = 0.056; //灯条物理长度 单位：米
static const double ARMOR_WIDTH = 0.135; // 装甲板宽带 单位：米

// ----------------------------------------------------------------------------
// object_points —— 本次作业第一项：装甲板 4 个角点的 3D 坐标
//
// 这些点是"标准模板"，告诉算法真实装甲板长什么形状；
// solvePnP 会拿它和图像上检测到的 4 个点做匹配，反推出相机位姿。
//
// ★ 单位必须是"米"，和 LIGHTBAR_LENGTH / ARMOR_WIDTH 一致。
//   如果这里用毫米，解出来的 z 会是"毫米值"，比如 483 而不是 0.483。
//
// 坐标约定（与课件 Class_2 保持一致）：
//   原点  -> 装甲板四角点的中心
//   x 轴  -> 沿灯条方向（装甲板高度方向），上负下正
//   y 轴  -> 沿装甲板宽度方向，左负右正
//   z 轴  -> 垂直于装甲板表面
//
// ★ 关键：x 用的是 56 mm 的灯条长度，y 用的是 135 mm 的板宽，千万别写反。
//   判据：Point1(left_top) 和 Point2(right_top) 只差 y 分量 → y 是左右方向；
//         Point1(left_top) 和 Point4(left_bottom) 只差 x 分量 → x 是上下方向。
//
// ★ 特别注意：这里用的是灯条长度 56 mm，而不是 get_pattern() 里
//   1.125 倍扩展后的 126 mm。那 1.125 只是为了抠图时取到完整装甲板，
//   和 PnP 用的点无关。Armor::points 存的是灯条的上下端点，间距就是 56 mm。
//
// ★ 现象解释：这样定义下，正对相机的装甲板 yaw ≈ ±90°。
//   因为 x 轴指向"下"，正对相机时几乎和相机的 y 轴重合，
//   于是 yaw = atan2(R(1,0), R(0,0)) = atan2(1, 0) ≈ 90°。
//   这是坐标系约定的结果，不是解算出错。
// ----------------------------------------------------------------------------
// 先把两个半长算出来，避免下面 8 处重复写 / 2.0，也方便统一修改
static const double HALF_LIGHTBAR_LENGTH = LIGHTBAR_LENGTH / 2.0;   // 0.028 m
static const double HALF_ARMOR_WIDTH = ARMOR_WIDTH / 2.0;           // 0.0675 m

// 4 个角点，顺序必须和 solve() 传入的 2D 点（armor.points）严格一一对应：
//   armor.points 的顺序是 left.top, right.top, right.bottom, left.bottom
// 顺序错一个，解出来的姿态就会差 90° 甚至完全错误，而且重投影误差可能依然很小
static const std::vector<cv::Point3f> object_points {
    {-HALF_LIGHTBAR_LENGTH, -HALF_ARMOR_WIDTH, 0},   //Point 1   left_top     左上角
    {-HALF_LIGHTBAR_LENGTH,  HALF_ARMOR_WIDTH, 0},   //Point 2   right_top    右上角
    { HALF_LIGHTBAR_LENGTH,  HALF_ARMOR_WIDTH, 0},   //Point 3   right_bottom 右下角
    { HALF_LIGHTBAR_LENGTH, -HALF_ARMOR_WIDTH, 0}    //Point 4   left_bottom  左下角
 };
// 第三个分量恒为 0：所有点都在 z=0 这个平面上，因为装甲板本身是个平面

// 弧度 → 角度的换算系数（180/π ≈ 57.2958）
// 反三角函数算出来的都是弧度，显示给人看时要乘上它
const double RAD2DEG = 180.0 / CV_PI;

// ----------------------------------------------------------------------------
// SixDofs —— 6 个自由度的结果打包
//   位置 3 个自由度（x, y, z）+ 姿态 3 个自由度（yaw, pitch, roll）
// ----------------------------------------------------------------------------
 struct SixDofs
 {  
    cv::Vec3d position; //x, y, z     单位：米，相机坐标系下的装甲板中心位置
    cv::Vec3d euler;    // yaw, pitch, roll   单位：度（注意不是弧度！）
 };
 
// ----------------------------------------------------------------------------
// Solver —— 位姿解算类
//
// 为什么四个方法要拆开写而不是全塞进一个函数？
//   1. 便于单测：欧拉角算错了，可以只给 mat2euler 喂一个已知矩阵，不用跑整个检测流程
//   2. 便于复用：卡尔曼滤波预测出来的姿态是矩阵形式，可以直接调 mat2euler 转角度
//   3. 职责单一：solve 只负责解算，mat2euler 只负责角度换算
// ----------------------------------------------------------------------------
class Solver
{
private:
    cv::Mat t_vec;      //平移vector   3x1，单位米，相机坐标系下的位置
    cv::Mat r_vec;      //旋转vector   3x1，轴角表示：方向=旋转轴，模长=旋转角(弧度)
    cv::Mat r_mat;      //旋转Mat      3x3，正交矩阵，RᵀR=I 且 det(R)=+1
    SixDofs six_dofs;   //6自由度信息  最终结果，通过 get6dof() 取
public:
    // 三个 getter：只读访问中间结果，调试时很有用
    // 定义在类内部 = 隐式 inline，所以可以放在头文件里
    cv::Mat getTvec(){return t_vec;}     // 取平移向量
    cv::Mat getRvec(){return r_vec;}     // 取旋转向量（轴角）
    cv::Mat getRmat(){return r_mat;}     // 取旋转矩阵

    // 解算：3D 参考点 + 2D 检测点 → r_vec / t_vec / six_dofs.position
    // 这两个 vector 的长度必须相同且顺序一一对应，顺序错了姿态就错了
    bool solve( const std::vector<cv::Point3f> & obj_points,
                const std::vector<cv::Point2f> & armor_points);

    // 旋转向量 → 旋转矩阵（内部调 cv::Rodrigues）
    bool vec2mat(const cv::Mat & rvec);

    // 旋转矩阵 → 欧拉角（内部用 asin / atan2 反解，注意万向锁）
    bool mat2euler(const cv::Mat & rmat);

    // 便捷入口：vec2mat + mat2euler 一条龙，r_vec → euler
    bool vec2euler();

    // 取最终结果（位置 + 欧拉角）
    SixDofs get6dof(){return six_dofs;}
};


} // namespace Solver        ← 注意：这里的注释写的是 Solver，但命名空间名其实是 task，
                            //   属于老师的笔误。不影响编译，但别被误导
                            //   （namespace task 从第 21 行就开始了）

#endif  // 头文件保护结束
