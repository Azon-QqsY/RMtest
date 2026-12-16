#include "rune_vision/geometry.hpp"
#include <algorithm>

namespace rv {

    M3 mul(const M3 & a, const M3 & b)
    {
        M3 r;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
            {
                double s = 0;
                for (int k = 0; k < 3; ++k){
                    s += a.m[i][k] * b.m[k][j];
                }
                r.m[i][j] = s;
            }
        return r;
    }

    V3 mul(const M3 & a, const V3 & v)
    {
        return {a.m[0][0] * v.x + a.m[0][1] * v.y + a.m[0][2] * v.z,
                a.m[1][0] * v.x + a.m[1][1] * v.y + a.m[1][2] * v.z,
                a.m[2][0] * v.x + a.m[2][1] * v.y + a.m[2][2] * v.z};
    }

    M3 rotX(double r)
    {
        M3 m;
        const double c = std::cos(r);
        const double s = std::sin(r);
        m.m[1][1] = c; m.m[1][2] = -s;
        m.m[2][1] = s; m.m[2][2] = c;
        return m;
    }

    M3 rotZ(double r)
    {
        M3 m;
        const double c = std::cos(r);
        const double s = std::sin(r);
        m.m[0][0] = c; m.m[0][1] = -s;
        m.m[1][0] = s; m.m[1][1] = c;
        return m;
    }

    Q4 normalized(Q4 q)
    {
        const double n = std::sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
        if (n < 1e-12){return {};}
        return {q.w / n, q.x / n, q.y / n, q.z / n};
    }

    M3 quatToMat(Q4 q)
    {
        q = normalized(q);
        const double w = q.w, x = q.x, y = q.y, z = q.z;
        M3 m;
        m.m[0][0] = 1 - 2*(y*y + z*z); 
        m.m[0][1] = 2*(x*y - w*z);
        m.m[0][2] = 2*(x*z+ w*y);
        m.m[1][0] = 2*(x*y + w*z);
        m.m[1][1] = 1 - 2*(x*x + z*z); 
        m.m[1][2] = 2*(y*z- w*x);
        m.m[2][0] = 2*(x*z - w*y);
        m.m[2][1] = 2*(y*z + w*x);
        m.m[2][2] = 1 - 2*(x*x + y*y);
        return m;
    }

    double rad2deg(double r) { return r * 180.0 / kPi; }

    V3 muzzlePosition(double yaw, double pitch)
    {
        // pitch 系里的枪口点 (0, 0.095, 0)：先绕 X 转 pitch，再绕 Z 转 yaw
        const V3 local{0.0, kMuzzleY * std::cos(pitch), kMuzzleY * std::sin(pitch)};
        const V3 r = mul(rotZ(yaw), local);
        return {kBaseX + r.x, kBaseY + r.y, kBaseZ + kYawZ + kPitchZ + r.z};
    }

    V3 cameraPosition(double yaw, double pitch)
    {
        const V3 local{0.0, kCamY, kCamZ};
        const V3 p = mul(rotX(pitch), local);
        const V3 r = mul(rotZ(yaw), p);
        return {kBaseX + r.x, kBaseY + r.y, kBaseZ + kYawZ + kPitchZ + r.z};
    }

    V3 opticalToWorld(const V3 & p_optical, const V3 & cam, const Q4 & q_link)
    {
        // A：传感器系 <- 光学系
        M3 A;
        A.m[0][0] = 0; A.m[0][1] = 0; A.m[0][2] = 1;
        A.m[1][0] = -1; A.m[1][1] = 0; A.m[1][2] = 0;
        A.m[2][0] = 0; A.m[2][1] = -1; A.m[2][2] = 0;

        const M3 r_sensor = mul(quatToMat(q_link), rotZ(kPi / 2.0));  // 相机安装 Rz(90°)
        const V3 p_gz = mul(A, p_optical);
        return cam + mul(r_sensor, p_gz);
    }

    Aim solveAim(const V3 & muzzle, const V3 & target, double speed)
    {
        Aim out;
        const double dx = target.x - muzzle.x;
        const double dy = target.y - muzzle.y;
        const double dz = target.z - muzzle.z;
        const double d = std::hypot(dx, dy);

        out.yaw = std::atan2(-dx, dy); // 蓝方：yaw=0 指向 +Y，逆时针为正
        out.yaw = std::max(-kYawLimit, std::min(kYawLimit, out.yaw));

        if (!(speed > 0) || d < 1e-6) { out.pitch = 0; return out; }

        const auto f = [&](double th) {
            const double c = std::cos(th);
            return d * std::tan(th) - 0.5 * kG * d * d / (speed * speed * c * c) - dz;
        };

        double lo = kPitchMin, hi = kPitchMax;
        if (f(lo) > 0) { out.pitch = lo; return out; }
        if (f(hi) < 0) { out.pitch = hi; return out; }
        for (int i = 0; i < 80; ++i) {
            const double mid = 0.5 * (lo + hi);
            if (f(mid) < 0) lo = mid; else hi = mid;
        }
        out.pitch = 0.5 * (lo + hi);
        return out;
    }

    Aim solveAimIterative(const V3 & target, double speed, double yaw0, double pitch0, int iterations)
    {
        double yaw = yaw0, pitch = pitch0;
        Aim s;

        for (int i = 0; i < iterations; ++i) {
            s = solveAim(muzzlePosition(yaw, pitch), target, speed);
            yaw = s.yaw; pitch = s.pitch;
        }
    return s;
    }
}
// namespace rv