#include "sim/CarMesh3D.h"

#include <cmath>

namespace sim {

namespace {
constexpr double kPi = 3.14159265358979323846;

void appendTri(std::vector<Tri3D>& out,
               const cv::Vec3f& a, const cv::Vec3f& b, const cv::Vec3f& c,
               const cv::Vec3b& col) {
    cv::Vec3f e1 = b - a;
    cv::Vec3f e2 = c - a;
    cv::Vec3f n = e1.cross(e2);
    float len = std::sqrt(n.dot(n));
    if (len < 1e-7f) return;
    n *= (1.0f / len);
    out.push_back({a, b, c, n, col});
}

void appendQuad(std::vector<Tri3D>& out,
                const cv::Vec3f& p0, const cv::Vec3f& p1,
                const cv::Vec3f& p2, const cv::Vec3f& p3,
                const cv::Vec3b& col) {
    appendTri(out, p0, p1, p2, col);
    appendTri(out, p0, p2, p3, col);
}

void appendBox(std::vector<Tri3D>& out,
               float x0, float x1, float y0, float y1, float z0, float z1,
               const cv::Vec3b& top_col,
               const cv::Vec3b& side_col,
               const cv::Vec3b& front_col) {
    cv::Vec3f p000(x0, y0, z0), p100(x1, y0, z0), p110(x1, y1, z0), p010(x0, y1, z0);
    cv::Vec3f p001(x0, y0, z1), p101(x1, y0, z1), p111(x1, y1, z1), p011(x0, y1, z1);
    appendQuad(out, p001, p101, p111, p011, top_col);    // +Z top
    appendQuad(out, p010, p110, p100, p000, side_col);   // -Z bottom
    appendQuad(out, p100, p110, p111, p101, front_col);  // +X front
    appendQuad(out, p010, p000, p001, p011, side_col);   // -X rear
    appendQuad(out, p010, p011, p111, p110, side_col);   // +Y left
    appendQuad(out, p100, p101, p001, p000, side_col);   // -Y right
}

void appendWheelY(std::vector<Tri3D>& out,
                  float cx, float cy, float cz,
                  float radius, float width,
                  double spin_rad,
                  const cv::Vec3b& hub_col) {
    const int segs = 14;
    const float y_l = cy + 0.5f * width;
    const float y_r = cy - 0.5f * width;
    const cv::Vec3b tread_a(38, 40, 44);
    const cv::Vec3b tread_b(62, 66, 72);

    cv::Vec3f center_l(cx, y_l, cz);
    cv::Vec3f center_r(cx, y_r, cz);

    for (int i = 0; i < segs; ++i) {
        double a0 = spin_rad + (2.0 * kPi * i) / segs;
        double a1 = spin_rad + (2.0 * kPi * (i + 1)) / segs;
        float dx0 = radius * static_cast<float>(std::cos(a0));
        float dz0 = radius * static_cast<float>(std::sin(a0));
        float dx1 = radius * static_cast<float>(std::cos(a1));
        float dz1 = radius * static_cast<float>(std::sin(a1));

        cv::Vec3f l0(cx + dx0, y_l, cz + dz0);
        cv::Vec3f l1(cx + dx1, y_l, cz + dz1);
        cv::Vec3f r0(cx + dx0, y_r, cz + dz0);
        cv::Vec3f r1(cx + dx1, y_r, cz + dz1);

        // Tread surface (outward normal)
        appendQuad(out, r0, l0, l1, r1, (i % 2 == 0) ? tread_a : tread_b);
        // Side caps
        appendTri(out, center_l, l1, l0, hub_col);
        appendTri(out, center_r, r0, r1, hub_col);
    }
}

void appendCylinderZ(std::vector<Tri3D>& out,
                     float cx, float cy, float z0, float z1, float radius,
                     const cv::Vec3b& col) {
    const int segs = 14;
    cv::Vec3f top_c(cx, cy, z1);
    cv::Vec3f bot_c(cx, cy, z0);
    for (int i = 0; i < segs; ++i) {
        double a0 = (2.0 * kPi * i) / segs;
        double a1 = (2.0 * kPi * (i + 1)) / segs;
        float x0 = cx + radius * static_cast<float>(std::cos(a0));
        float y0 = cy + radius * static_cast<float>(std::sin(a0));
        float x1 = cx + radius * static_cast<float>(std::cos(a1));
        float y1 = cy + radius * static_cast<float>(std::sin(a1));
        appendQuad(out, {x0, y0, z0}, {x1, y1, z0}, {x1, y1, z1}, {x0, y0, z1}, col);
        appendTri(out, top_c, {x0, y0, z1}, {x1, y1, z1}, col);
        appendTri(out, bot_c, {x1, y1, z0}, {x0, y0, z0}, col);
    }
}

}  // namespace

CarMesh3D::CarMesh3D(const VehicleParams& vp, const CameraParams& cp)
    : vp_(vp), cp_(cp) {}

std::vector<Tri3D> CarMesh3D::buildWorldTriangles(
    const VehiclePose2D& pose,
    double wheel_spin_rad,
    const std::array<bool, 4>& wheel_on_line,
    const std::array<bool, 4>& wheel_in_box) const {

    std::vector<Tri3D> local;
    local.reserve(360);

    // 1. Chassis Lower Tub (0.310 x 0.164 x 0.066 m)
    const cv::Vec3b silver_top(182, 188, 194);
    const cv::Vec3b silver_side(145, 152, 160);
    const cv::Vec3b dark_front(75, 80, 88);
    appendBox(local, -0.155f, 0.155f, -0.082f, 0.082f, 0.022f, 0.088f,
              silver_top, silver_side, dark_front);

    // Orange NavBOX side accent panels
    const cv::Vec3b orange_accent(40, 130, 235);
    appendBox(local, -0.045f, 0.065f, -0.084f, -0.081f, 0.055f, 0.078f,
              orange_accent, orange_accent, orange_accent);
    appendBox(local, -0.045f, 0.065f, 0.081f, 0.084f, 0.055f, 0.078f,
              orange_accent, orange_accent, orange_accent);

    // 2. Upper Canopy & Front Visor (NavBOX silhouette)
    appendBox(local, -0.070f, 0.080f, -0.080f, 0.080f, 0.088f, 0.135f,
              silver_top, silver_side, dark_front);
    // Front overhanging visor
    appendBox(local, 0.080f, 0.172f, -0.075f, 0.075f, 0.128f, 0.142f,
              silver_top, silver_side, silver_side);
    // Copper/bronze accent under front visor
    const cv::Vec3b copper(55, 105, 165);
    appendBox(local, 0.082f, 0.140f, -0.055f, 0.055f, 0.092f, 0.126f,
              copper, copper, copper);

    // Sloped rear hatch (-0.070.. -0.145, Z 0.135 -> 0.088)
    cv::Vec3f rf0(-0.070f, -0.080f, 0.135f), rf1(-0.070f, 0.080f, 0.135f);
    cv::Vec3f rr0(-0.145f, -0.080f, 0.088f), rr1(-0.145f, 0.080f, 0.088f);
    cv::Vec3f rb0(-0.070f, -0.080f, 0.088f), rb1(-0.070f, 0.080f, 0.088f);
    appendQuad(local, rr0, rf0, rf1, rr1, silver_top);
    appendTri(local, rb0, rf0, rr0, silver_side);
    appendTri(local, rb1, rr1, rf1, silver_side);

    // 3. Top LiDAR Puck (+0.075, 0.0, 0.137..0.175)
    appendCylinderZ(local, 0.075f, 0.0f, 0.137f, 0.175f, 0.036f, cv::Vec3b(32, 34, 38));

    // 4. Front USB Camera centered at (+0.162, 0.0, +0.120) with cyan lens at +0.175
    const float cam_x = static_cast<float>(cp_.mount_x);
    const float cam_y = static_cast<float>(cp_.mount_y);
    const float cam_z = static_cast<float>(cp_.mount_z);
    appendBox(local, cam_x - 0.021f, cam_x + 0.005f,
              cam_y - 0.023f, cam_y + 0.023f,
              cam_z - 0.012f, cam_z + 0.012f,
              cv::Vec3b(42, 44, 48), cv::Vec3b(36, 38, 42), cv::Vec3b(255, 200, 40));

    // 5. Dual Rear Tilted Wi-Fi Antennas
    const cv::Vec3b ant_col(45, 48, 54);
    for (float sy : {-0.052f, 0.052f}) {
        const float w = 0.005f;
        cv::Vec3f b0(-0.115f - w, sy - w, 0.105f), b1(-0.115f + w, sy - w, 0.105f);
        cv::Vec3f b2(-0.115f + w, sy + w, 0.105f), b3(-0.115f - w, sy + w, 0.105f);
        cv::Vec3f t0(-0.145f - w, sy - w, 0.245f), t1(-0.145f + w, sy - w, 0.245f);
        cv::Vec3f t2(-0.145f + w, sy + w, 0.245f), t3(-0.145f - w, sy + w, 0.245f);
        appendQuad(local, b0, b1, t1, t0, ant_col);
        appendQuad(local, b1, b2, t2, t1, ant_col);
        appendQuad(local, b2, b3, t3, t2, ant_col);
        appendQuad(local, b3, b0, t0, t3, ant_col);
        appendQuad(local, t0, t1, t2, t3, ant_col);
    }

    // 6. Four Mecanum Wheels at (±wheelbase/2, ±track/2, wheel_radius)
    const float hx = 0.5f * static_cast<float>(vp_.wheelbase);
    const float hy = 0.5f * static_cast<float>(vp_.track);
    const float wr = static_cast<float>(vp_.wheel_radius);
    const float ww = static_cast<float>(vp_.wheel_width);
    const std::array<std::pair<float, float>, 4> wpos = {{
        { hx,  hy},  // FL
        { hx, -hy},  // FR
        {-hx,  hy},  // RL
        {-hx, -hy}   // RR
    }};

    for (size_t i = 0; i < 4; ++i) {
        cv::Vec3b hub_col(232, 235, 240);
        if (wheel_on_line[i]) {
            hub_col = cv::Vec3b(50, 50, 245);   // Red alert on line
        } else if (wheel_in_box[i]) {
            hub_col = cv::Vec3b(160, 240, 80);  // Green-cyan inside box
        }
        appendWheelY(local, wpos[i].first, wpos[i].second, wr, wr, ww, wheel_spin_rad, hub_col);
    }

    // Transform local -> world
    const float c = static_cast<float>(std::cos(pose.theta));
    const float s = static_cast<float>(std::sin(pose.theta));
    const float px = static_cast<float>(pose.x);
    const float py = static_cast<float>(pose.y);

    auto xfPt = [&](const cv::Vec3f& p) -> cv::Vec3f {
        return cv::Vec3f(px + p[0] * c - p[1] * s,
                         py + p[0] * s + p[1] * c,
                         p[2]);
    };
    auto xfNorm = [&](const cv::Vec3f& n) -> cv::Vec3f {
        return cv::Vec3f(n[0] * c - n[1] * s,
                         n[0] * s + n[1] * c,
                         n[2]);
    };

    for (auto& tri : local) {
        tri.v0 = xfPt(tri.v0);
        tri.v1 = xfPt(tri.v1);
        tri.v2 = xfPt(tri.v2);
        tri.normal = xfNorm(tri.normal);
    }
    return local;
}

}  // namespace sim
