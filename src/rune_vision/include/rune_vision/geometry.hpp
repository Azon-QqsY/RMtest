//依靠ai编写的纯数学模块，解决坐标变换、枪口正解、弹道等问题

#pragma once
#include <cmath>

namespace rv {

    constexpr double kPi = 3.14159265358979323846;
    constexpr double kG = 9.81;
    constexpr double kBarOffset = 0.0475;// 灯条中心到靶心（m）
    constexpr double kBaseX = 0.0;// 蓝方发射架基座
    constexpr double kBaseY = -2.07;
    constexpr double kBaseZ = 0.31;
    constexpr double kYawZ = 0.04;// yaw_link 抬升
    constexpr double kPitchZ = 0.145;// pitch_link 抬升
    constexpr double kMuzzleY = 0.095;// 枪口在 pitch 系
    constexpr double kCamY = 0.036;// 相机在 pitch 系
    constexpr double kCamZ = 0.075;
    constexpr double kYawLimit = kPi / 2.0;
    constexpr double kPitchMin = -10.0 * kPi / 180.0;
    constexpr double kPitchMax = 45.0 * kPi / 180.0;

    struct V3 { double x{0}, y{0}, z{0}; };
    inline V3 operator+(const V3 & a, const V3 & b) {return {a.x + b.x, a.y + b.y, a.z+ b.z}; }
    inline V3 operator-(const V3 & a, const V3 & b) {return {a.x - b.x, a.y - b.y, a.z- b.z};}
    inline V3 operator*(const V3 & a, double s) { return {a.x * s, a.y * s, a.z * s}; }

    struct Q4 { double w{1}, x{0}, y{0}, z{0}; };
    struct M3 { double m[3][3]{{1,0,0},{0,1,0},{0,0,1}}; };

    M3 mul(const M3 & a, const M3 & b);
    V3 mul(const M3 & a, const V3 & v);
    M3 rotX(double r);
    M3 rotZ(double r);
    M3 quatToMat(Q4 q);
    Q4 normalized(Q4 q);

    double rad2deg(double r);
    V3 muzzlePosition(double yaw, double pitch);
    V3 cameraPosition(double yaw, double pitch);
    /// 光学系（OpenCV）-> 世界系：P = cam + R(q)·Rz(90°)·A·p_cv
    V3 opticalToWorld(const V3 & p_optical, const V3 & camera_position, const Q4 & q_link);

    struct Aim { double yaw{0}, pitch{0}; };
    Aim solveAim(const V3 & muzzle, const V3 & target, double speed);
    Aim solveAimIterative(const V3 & target, double speed, double yaw0, double pitch0, int iterations = 3);
}

// namespace rv