#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

constexpr double PI = 3.14159265358979323846;
constexpr double RAD2DEG = 180.0 / PI;

using Vec3 = std::array<double, 3>;
using Quat = std::array<double, 4>; // [q1, q2, q3, q4] where q4 is scalar part
using Mat3 = std::array<std::array<double, 3>, 3>;

struct State {
    Quat q;   //  Attitude quaternion [q1, q2, q3, q4]
    Vec3 w;   // Body angular velocity [w1, w2, w3] (rad/s)
};

struct Sample {
    double t;
    Quat q;
    Vec3 w;
    Vec3 u;
    double eigenangle_deg;
};

struct ControllerCase {
    std::string name;
    std::string formula;
    Mat3 K;
    Mat3 D;
    double mu;
    std::string color;
    std::string dash;
    std::vector<Sample> history;
};

// -------------------- Linear Algebra & Quaternion Helpers --------------------

Vec3 matVec(const Mat3& A, const Vec3& x) {
    Vec3 y{0.0, 0.0, 0.0};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            y[i] += A[i][j] * x[j];
    return y;
}

Vec3 vecAdd(const Vec3& a, const Vec3& b) {
    return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}

Vec3 vecSub(const Vec3& a, const Vec3& b) {
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}

Vec3 vecScale(const Vec3& a, double s) {
    return {a[0] * s, a[1] * s, a[2] * s};
}

double dot3(const Vec3& a, const Vec3& b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

// Skew-symmetric matrix Omega defined in Eq. (2): Omega * v = -(w x v)
Mat3 skewOmega(const Vec3& w) {
    return {{
        { 0.0,   w[2], -w[1]},
        {-w[2],  0.0,   w[0]},
        { w[1], -w[0],  0.0 }
    }};
}

Mat3 invert3x3(const Mat3& M) {
    double c00 =  (M[1][1] * M[2][2] - M[1][2] * M[2][1]);
    double c01 = -(M[1][0] * M[2][2] - M[1][2] * M[2][0]);
    double c02 =  (M[1][0] * M[2][1] - M[1][1] * M[2][0]);

    double c10 = -(M[0][1] * M[2][2] - M[0][2] * M[2][1]);
    double c11 =  (M[0][0] * M[2][2] - M[0][2] * M[2][0]);
    double c12 = -(M[0][0] * M[2][1] - M[0][1] * M[2][0]);

    double c20 =  (M[0][1] * M[1][2] - M[0][2] * M[1][1]);
    double c21 = -(M[0][0] * M[1][2] - M[0][2] * M[1][0]);
    double c22 =  (M[0][0] * M[1][1] - M[0][1] * M[1][0]);

    double det = M[0][0] * c00 + M[0][1] * c01 + M[0][2] * c02;
    Mat3 inv{};
    inv[0][0] = c00 / det; inv[0][1] = c10 / det; inv[0][2] = c20 / det;
    inv[1][0] = c01 / det; inv[1][1] = c11 / det; inv[1][2] = c21 / det;
    inv[2][0] = c02 / det; inv[2][1] = c12 / det; inv[2][2] = c22 / det;
    return inv;
}

Quat normalizeQuat(const Quat& q) {
    double n = std::sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
    return {q[0] / n, q[1] / n, q[2] / n, q[3] / n};
}

// Error quaternion qe = qc^{-1} (x) q from Eq. (6)
Quat errorQuaternion(const Quat& q, const Quat& qc) {
    return {
         qc[3]*q[0] + qc[2]*q[1] - qc[1]*q[2] - qc[0]*q[3],
        -qc[2]*q[0] + qc[3]*q[1] + qc[0]*q[2] - qc[1]*q[3],
         qc[1]*q[0] - qc[0]*q[1] + qc[3]*q[2] - qc[2]*q[3],
         qc[0]*q[0] + qc[1]*q[1] + qc[2]*q[2] + qc[3]*q[3]
    };
}

double eigenangleDeg(const Quat& qe) {
    double q4_clamped = std::clamp(std::abs(qe[3]), 0.0, 1.0);
    return 2.0 * std::acos(q4_clamped) * RAD2DEG;
}

// -------------------- Spacecraft Dynamics & Control Law --------------------

// Quaternion feedback regulator with gyroscopic decoupling: Eq. (9) & Remark 5 Eq. (29)
Vec3 computeControl(const State& s, const Quat& qc, const Mat3& Jn,
                    const Mat3& K, const Mat3& D, double mu, double sign_q4e0) {
    Quat qe = errorQuaternion(s.q, qc);
    Vec3 qe_vec{qe[0], qe[1], qe[2]};

    Mat3 Om = skewOmega(s.w);
    // Decoupling term: -mu * Omega * Jn * w
    Vec3 gyro_cancel = vecScale(matVec(Om, matVec(Jn, s.w)), -mu);
    // Rate damping term: -D * w
    Vec3 rate_fb = vecScale(matVec(D, s.w), -1.0);
    // Error quaternion feedback: -sign(q4e(0)) * K * qe
    Vec3 quat_fb = vecScale(matVec(K, qe_vec), -sign_q4e0);

    return vecAdd(vecAdd(gyro_cancel, rate_fb), quat_fb);
}

// Coupled nonlinear equations of motion
State derivatives(const State& s, const Mat3& J_true, const Mat3& J_true_inv, const Vec3& u) {
    Mat3 Om = skewOmega(s.w);
    Vec3 q_vec{s.q[0], s.q[1], s.q[2]};
    double q4 = s.q[3];

    // q_dot = 0.5 * Omega * q + 0.5 * q4 * w
    Vec3 q_dot = vecAdd(vecScale(matVec(Om, q_vec), 0.5), vecScale(s.w, 0.5 * q4));
    // q4_dot = -0.5 * w^T * q
    double q4_dot = -0.5 * dot3(s.w, q_vec);

    // J * w_dot = Omega * J * w + u
    Vec3 rhs = vecAdd(matVec(Om, matVec(J_true, s.w)), u);
    Vec3 w_dot = matVec(J_true_inv, rhs);

    return {{q_dot[0], q_dot[1], q_dot[2], q4_dot}, w_dot};
}

State addScaledState(const State& a, const State& b, double h) {
    return {
        {a.q[0] + h * b.q[0], a.q[1] + h * b.q[1], a.q[2] + h * b.q[2], a.q[3] + h * b.q[3]},
        {a.w[0] + h * b.w[0], a.w[1] + h * b.w[1], a.w[2] + h * b.w[2]}
    };
}

State rk4Step(const State& s, double dt, const Quat& qc,
              const Mat3& J_true, const Mat3& J_true_inv, const Mat3& Jn,
              const Mat3& K, const Mat3& D, double mu, double sign_q4e0) {
    auto f = [&](const State& st) {
        Vec3 u = computeControl(st, qc, Jn, K, D, mu, sign_q4e0);
        return derivatives(st, J_true, J_true_inv, u);
    };

    State k1 = f(s);
    State k2 = f(addScaledState(s, k1, 0.5 * dt));
    State k3 = f(addScaledState(s, k2, 0.5 * dt));
    State k4 = f(addScaledState(s, k3, dt));

    State next{};
    for (int i = 0; i < 4; ++i)
        next.q[i] = s.q[i] + (dt / 6.0) * (k1.q[i] + 2.0 * k2.q[i] + 2.0 * k3.q[i] + k4.q[i]);
    for (int i = 0; i < 3; ++i)
        next.w[i] = s.w[i] + (dt / 6.0) * (k1.w[i] + 2.0 * k2.w[i] + 2.0 * k3.w[i] + k4.w[i]);

    next.q = normalizeQuat(next.q);
    return next;
}

// -------------------- Plotting -------------------  //

struct PlotBox {
    double x, y, w, h;
    double xmin, xmax, ymin, ymax;
    std::string title, xlabel, ylabel;
};

double mapX(const PlotBox& b, double val) {
    return b.x + (val - b.xmin) / (b.xmax - b.xmin) * b.w;
}

double mapY(const PlotBox& b, double val) {
    return b.y + b.h - (val - b.ymin) / (b.ymax - b.ymin) * b.h;
}

void drawAxes(std::ostringstream& svg, const PlotBox& b, int xticks, int yticks,
              bool zero_x = false, bool zero_y = false) {
    // Plot frame
    svg << "<rect x=\"" << b.x << "\" y=\"" << b.y << "\" width=\"" << b.w
        << "\" height=\"" << b.h << "\" fill=\"#ffffff\" stroke=\"#334155\" stroke-width=\"1.2\"/>\n";

    // Vertical grid & X ticks
    for (int i = 0; i <= xticks; ++i) {
        double xv = b.xmin + (b.xmax - b.xmin) * i / xticks;
        double xp = mapX(b, xv);
        svg << "<line x1=\"" << xp << "\" y1=\"" << b.y << "\" x2=\"" << xp << "\" y2=\"" << (b.y + b.h)
            << "\" stroke=\"#e2e8f0\" stroke-width=\"1\"/>\n";
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%.2g", std::abs(xv) < 1e-9 ? 0.0 : xv);
        svg << "<text x=\"" << xp << "\" y=\"" << (b.y + b.h + 16)
            << "\" text-anchor=\"middle\" font-size=\"11\" fill=\"#475569\">" << buf << "</text>\n";
    }

    // Horizontal grid & Y ticks
    for (int i = 0; i <= yticks; ++i) {
        double yv = b.ymin + (b.ymax - b.ymin) * i / yticks;
        double yp = mapY(b, yv);
        svg << "<line x1=\"" << b.x << "\" y1=\"" << yp << "\" x2=\"" << (b.x + b.w) << "\" y2=\"" << yp
            << "\" stroke=\"#e2e8f0\" stroke-width=\"1\"/>\n";
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%.2g", std::abs(yv) < 1e-9 ? 0.0 : yv);
        svg << "<text x=\"" << (b.x - 7) << "\" y=\"" << (yp + 4)
            << "\" text-anchor=\"end\" font-size=\"11\" fill=\"#475569\">" << buf << "</text>\n";
    }

    // Highlight zero axes if inside range
    if (zero_x && b.xmin < 0.0 && b.xmax > 0.0) {
        double x0 = mapX(b, 0.0);
        svg << "<line x1=\"" << x0 << "\" y1=\"" << b.y << "\" x2=\"" << x0 << "\" y2=\"" << (b.y + b.h)
            << "\" stroke=\"#94a3b8\" stroke-width=\"1\" stroke-dasharray=\"3,3\"/>\n";
    }
    if (zero_y && b.ymin < 0.0 && b.ymax > 0.0) {
        double y0 = mapY(b, 0.0);
        svg << "<line x1=\"" << b.x << "\" y1=\"" << y0 << "\" x2=\"" << (b.x + b.w) << "\" y2=\"" << y0
            << "\" stroke=\"#94a3b8\" stroke-width=\"1\" stroke-dasharray=\"3,3\"/>\n";
    }

    // Title and axis labels
    svg << "<text x=\"" << (b.x + b.w * 0.5) << "\" y=\"" << (b.y - 10)
        << "\" text-anchor=\"middle\" font-size=\"13\" font-weight=\"bold\" fill=\"#0f172a\">"
        << b.title << "</text>\n";
    svg << "<text x=\"" << (b.x + b.w * 0.5) << "\" y=\"" << (b.y + b.h + 34)
        << "\" text-anchor=\"middle\" font-size=\"11.5\" fill=\"#1e293b\">"
        << b.xlabel << "</text>\n";
    svg << "<text transform=\"translate(" << (b.x - 42) << "," << (b.y + b.h * 0.5) << ") rotate(-90)\" "
        << "text-anchor=\"middle\" font-size=\"11.5\" fill=\"#1e293b\">"
        << b.ylabel << "</text>\n";
}

template <typename XFunc, typename YFunc>
void drawCurve(std::ostringstream& svg, const PlotBox& b, const std::vector<Sample>& data,
               XFunc xf, YFunc yf, const std::string& color, const std::string& dash, double width = 2.0) {
    svg << "<polyline fill=\"none\" stroke=\"" << color << "\" stroke-width=\"" << width << "\"";
    if (!dash.empty()) svg << " stroke-dasharray=\"" << dash << "\"";
    svg << " points=\"";
    for (size_t i = 0; i < data.size(); ++i) {
        double xp = std::clamp(mapX(b, xf(data[i])), b.x, b.x + b.w);
        double yp = std::clamp(mapY(b, yf(data[i])), b.y, b.y + b.h);
        svg << std::fixed << std::setprecision(1) << xp << "," << yp << " ";
    }
    svg << "\"/>\n";
}

void writeSVGPlot(const std::string& filename, const std::vector<ControllerCase>& cases) {
    std::ostringstream svg;
    svg << R"(<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" width="1420" height="880" viewBox="0 0 1420 880"
     style="font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, Helvetica, Arial, sans-serif; background:#f8fafc;">
)";

    //header 
    svg << "<text x=\"710\" y=\"32\" text-anchor=\"middle\" font-size=\"18\" font-weight=\"bold\" fill=\"#0f172a\">"
        << "Quaternion Feedback Regulator for Spacecraft Eigenaxis Rotations (Wie, Weiss, &amp; Arapostathis, 1989)</text>\n";
    svg << "<text x=\"710\" y=\"52\" text-anchor=\"middle\" font-size=\"12.5\" fill=\"#475569\">"
        << "Initial Attitude q(0) = [0.57, 0.57, 0.57, 0.159] (161.7 deg)  -&gt;  Target Attitude qc = [0, 0, 0, 1]  |  10% Inertia Uncertainty, w(0) = 0.01 rad/s</text>\n";

    //  legend
    double lx = 195.0;
    for (const auto& c : cases) {
        svg << "<line x1=\"" << lx << "\" y1=\"74\" x2=\"" << (lx + 34) << "\" y2=\"74\" stroke=\""
            << c.color << "\" stroke-width=\"2.6\"";
        if (!c.dash.empty()) svg << " stroke-dasharray=\"" << c.dash << "\"";
        svg << "/>\n";
        svg << "<text x=\"" << (lx + 40) << "\" y=\"78\" font-size=\"12\" font-weight=\"600\" fill=\"#1e293b\">"
            << c.name << ": " << c.formula << "</text>\n";
        lx += 270.0;
    }

    // Panel geometry (2 rows x 3 cols)
    const double pw = 385.0, ph = 305.0;
    const double colX[3] = {75.0, 540.0, 1005.0};
    const double rowY[2] = {125.0, 505.0};

    // Panel 1: Quaternion Time History for Case 4 (K = kJ)
    PlotBox p1{colX[0], rowY[0], pw, ph, 0.0, 100.0, -0.2, 1.1,
               "Quaternion Convergence (Case 4: K = kJ)", "Time (s)", "Quaternion Components"};
    drawAxes(svg, p1, 5, 6, false, true);
    const auto& c4_hist = cases[3].history;
    drawCurve(svg, p1, c4_hist, [](const Sample& s){ return s.t; }, [](const Sample& s){ return s.q[0]; }, "#2563eb", "", 2.1);
    drawCurve(svg, p1, c4_hist, [](const Sample& s){ return s.t; }, [](const Sample& s){ return s.q[1]; }, "#16a34a", "6,3", 2.0);
    drawCurve(svg, p1, c4_hist, [](const Sample& s){ return s.t; }, [](const Sample& s){ return s.q[2]; }, "#ea580c", "2,3", 2.0);
    drawCurve(svg, p1, c4_hist, [](const Sample& s){ return s.t; }, [](const Sample& s){ return s.q[3]; }, "#0f172a", "", 2.5);
    // Inline labels for q4 and q1..q3
    svg << "<text x=\"" << mapX(p1, 62) << "\" y=\"" << (mapY(p1, 1.0) - 7) << "\" font-size=\"11\" font-weight=\"bold\" fill=\"#0f172a\">q4 -> 1.0</text>\n";
    svg << "<text x=\"" << mapX(p1, 55) << "\" y=\"" << (mapY(p1, 0.0) - 7) << "\" font-size=\"11\" font-weight=\"bold\" fill=\"#2563eb\">q1, q2, q3 -> 0.0</text>\n";

    // Panel 2: Eigenangle-to-Go (deg) vs Time
    PlotBox p2{colX[1], rowY[0], pw, ph, 0.0, 100.0, 0.0, 180.0,
               "Eigenangle-to-Go vs. Time", "Time (s)", "Eigenangle (deg)"};
    drawAxes(svg, p2, 5, 6, false, false);
    for (const auto& c : cases) {
        drawCurve(svg, p2, c.history, [](const Sample& s){ return s.t; },
                  [](const Sample& s){ return s.eigenangle_deg; }, c.color, c.dash, 2.2);
    }

    // Panel 3: Body Angular Rate w1 vs Time
    PlotBox p3{colX[2], rowY[0], pw, ph, 0.0, 100.0, -0.25, 0.05,
               "Body Angular Velocity w1 vs. Time", "Time (s)", "w1 (rad/s)"};
    drawAxes(svg, p3, 5, 6, false, true);
    for (const auto& c : cases) {
        drawCurve(svg, p3, c.history, [](const Sample& s){ return s.t; },
                  [](const Sample& s){ return s.w[0]; }, c.color, c.dash, 2.1);
    }

    // Panel 4: Control Torque u1 vs time
    PlotBox p4{colX[0], rowY[1], pw, ph, 0.0, 100.0, -130.0, 40.0,
               "Control Torque u1 vs. Time", "Time (s)", "Torque u1 (N*m)"};
    drawAxes(svg, p4, 5, 6, false, true);
    for (const auto& c : cases) {
        drawCurve(svg, p4, c.history, [](const Sample& s){ return s.t; },
                  [](const Sample& s){ return s.u[0]; }, c.color, c.dash, 2.0);
    }

    // Panel 5: Phase-Plane q2 vs q1 (straight line = eigenaxis rotation)
    PlotBox p5{colX[1], rowY[1], pw, ph, -0.3, 0.7, -0.3, 0.7,
               "Eigenaxis Trajectory: q2 vs. q1", "q1", "q2"};
    drawAxes(svg, p5, 5, 5, true, true);
    // Ideal straight-line eigenaxis reference
    svg << "<line x1=\"" << mapX(p5, 0.57) << "\" y1=\"" << mapY(p5, 0.57)
        << "\" x2=\"" << mapX(p5, 0.0) << "\" y2=\"" << mapY(p5, 0.0)
        << "\" stroke=\"#cbd5e1\" stroke-width=\"5\"/>\n";
    for (const auto& c : cases) {
        drawCurve(svg, p5, c.history, [](const Sample& s){ return s.q[0]; },
                  [](const Sample& s){ return s.q[1]; }, c.color, c.dash, 2.2);
    }
    svg << "<circle cx=\"" << mapX(p5, 0.57) << "\" cy=\"" << mapY(p5, 0.57) << "\" r=\"4.5\" fill=\"#dc2626\"/>\n";
    svg << "<text x=\"" << (mapX(p5, 0.57) - 5) << "\" y=\"" << (mapY(p5, 0.57) - 9)
        << "\" text-anchor=\"end\" font-size=\"10.5\" font-weight=\"bold\" fill=\"#dc2626\">Start (0.57, 0.57)</text>\n";
    svg << "<circle cx=\"" << mapX(p5, 0.0) << "\" cy=\"" << mapY(p5, 0.0) << "\" r=\"4.5\" fill=\"#0f172a\"/>\n";
    svg << "<text x=\"" << (mapX(p5, 0.0) - 8) << "\" y=\"" << (mapY(p5, 0.0) + 14)
        << "\" text-anchor=\"end\" font-size=\"10.5\" font-weight=\"bold\" fill=\"#0f172a\">Target (0, 0)</text>\n";

    // Panel 6: Phase-Plane q3 vs q1
    PlotBox p6{colX[2], rowY[1], pw, ph, -0.2, 0.7, -0.2, 0.7,
               "Eigenaxis Trajectory: q3 vs. q1", "q1", "q3"};
    drawAxes(svg, p6, 5, 5, true, true);
    svg << "<line x1=\"" << mapX(p6, 0.57) << "\" y1=\"" << mapY(p6, 0.57)
        << "\" x2=\"" << mapX(p6, 0.0) << "\" y2=\"" << mapY(p6, 0.0)
        << "\" stroke=\"#cbd5e1\" stroke-width=\"5\"/>\n";
    for (const auto& c : cases) {
        drawCurve(svg, p6, c.history, [](const Sample& s){ return s.q[0]; },
                  [](const Sample& s){ return s.q[2]; }, c.color, c.dash, 2.2);
    }
    svg << "<circle cx=\"" << mapX(p6, 0.57) << "\" cy=\"" << mapY(p6, 0.57) << "\" r=\"4.5\" fill=\"#dc2626\"/>\n";
    svg << "<circle cx=\"" << mapX(p6, 0.0) << "\" cy=\"" << mapY(p6, 0.0) << "\" r=\"4.5\" fill=\"#0f172a\"/>\n";

    svg << "</svg>\n";

    std::ofstream out(filename);
    out << svg.str();
}

// unessecary
// // -------------------- ASCII Terminal Plot -------------------- //

// void printAsciiConvergence(const std::vector<Sample>& hist) {
//     const int rows = 16;
//     const int cols = 68;
//     std::vector<std::string> grid(rows, std::string(cols, ' '));

//     for (const auto& s : hist) {
//         int c = std::clamp(static_cast<int>(std::round((s.t / 100.0) * (cols - 1))), 0, cols - 1);
//         int r_phi = std::clamp(rows - 1 - static_cast<int>(std::round((s.eigenangle_deg / 180.0) * (rows - 1))), 0, rows - 1);
//         int r_q4  = std::clamp(rows - 1 - static_cast<int>(std::round(((s.q[3] + 0.1) / 1.2) * (rows - 1))), 0, rows - 1);
//         grid[r_phi][c] = '*';
//         if (grid[r_q4][c] == ' ') grid[r_q4][c] = '.';
//     }

//     std::cout << "\nASCII Convergence Plot (Case 4: K = kJ) | '*' = Eigenangle phi(t) [180..0 deg], '.' = q4(t) [0..1]\n";
//     std::cout << "180 deg +" << std::string(cols, '-') << "+\n";
//     for (int r = 0; r < rows; ++r) {
//         double deg = 180.0 * (rows - 1 - r) / (rows - 1);
//         std::cout << std::setw(6) << std::fixed << std::setprecision(0) << deg << "  |" << grid[r] << "|\n";
//     }
//     std::cout << "  0 deg +" << std::string(cols, '-') << "+\n";
//     std::cout << "        t = 0s" << std::string(cols - 14, ' ') << "t = 100s\n";
// }

// -------------------- Main Simulation Driver --------------------

int main() {
    // Nominal principal moments of inertia (Section VI)
    const double J1 = 1200.0, J2 = 2200.0, J3 = 3100.0;
    Mat3 Jn{{
        {J1,  0.0, 0.0},
        {0.0, J2,  0.0},
        {0.0, 0.0, J3 }
    }};

    // Actual spacecraft inertia with off-diagonal products of inertia + 10% uncertainty
    Mat3 J_true{{
        {1.1 * 1200.0,  100.0,       -200.0      },
        {100.0,         1.1 * 2200.0, 300.0      },
        {-200.0,        300.0,        1.1 * 3100.0}
    }};
    Mat3 J_true_inv = invert3x3(J_true);

    // Design parameters: settling time ts = 50 s, critically damped (zeta = 1.0)
    const double wn = 0.158;                 // rad/s (Section VI)
    const double zeta = 1.0;
    const double k = 2.0 * wn * wn;          // 0.05
    const double d = 2.0 * zeta * wn;        // 0.316

    Mat3 D{{
        {d * J1, 0.0,    0.0   },
        {0.0,    d * J2, 0.0   },
        {0.0,    0.0,    d * J3}
    }};

    // Compute alpha and beta for Case 3 via Eqs. (26a)-(26b)
    double sumJ  = J1 + J2 + J3;
    double sumJ2 = J1 * J1 + J2 * J2 + J3 * J3;
    double sumInvJ = (1.0 / J1) + (1.0 / J2) + (1.0 / J3);
    double denom = 3.0 * sumJ2 - sumJ * sumJ;
    double alpha = (9.0 - sumInvJ * sumJ) / denom;
    double beta  = (sumInvJ * sumJ2 - 3.0 * sumJ) / denom;

    double k3_raw1 = 1.0 / (alpha * J1 + beta);
    double k3_raw2 = 1.0 / (alpha * J2 + beta);
    double k3_raw3 = 1.0 / (alpha * J3 + beta);
    double norm3 = 110.0 / k3_raw2;

    // Define the 4 controller gain cases normalized to K2 = 110
    std::vector<ControllerCase> cases = {
        {
            "Case 1", "K = k J^-1",
            Mat3{{{110.0 * J2 / J1, 0.0, 0.0}, {0.0, 110.0, 0.0}, {0.0, 0.0, 110.0 * J2 / J3}}},
            D, 1.0, "#dc2626", "6,3,1.5,3", {}
        },
        {
            "Case 2", "K = k I",
            Mat3{{{110.0, 0.0, 0.0}, {0.0, 110.0, 0.0}, {0.0, 0.0, 110.0}}},
            D, 1.0, "#d97706", "2,3", {}
        },
        {
            "Case 3", "K = (aJ + bI)^-1",
            Mat3{{{k3_raw1 * norm3, 0.0, 0.0}, {0.0, 110.0, 0.0}, {0.0, 0.0, k3_raw3 * norm3}}},
            D, 1.0, "#2563eb", "6,3", {}
        },
        {
            "Case 4", "K = k J",
            Mat3{{{k * J1, 0.0, 0.0}, {0.0, k * J2, 0.0}, {0.0, 0.0, k * J3}}},
            D, 1.0, "#059669", "", {}
        }
    };

    // Initial state and target commanded attitude
    Quat q0 = normalizeQuat({0.57, 0.57, 0.57, 0.159});
    Quat qc = {0.0, 0.0, 0.0, 1.0};
    Vec3 w0 = {0.01, 0.01, 0.01};

    Quat qe0 = errorQuaternion(q0, qc);
    double sign_q4e0 = (qe0[3] >= 0.0) ? 1.0 : -1.0;

    // Integration setup
    const double dt = 0.01;
    const double T_end = 100.0;
    const int steps = static_cast<int>(T_end / dt);
    const int record_stride = 10; // Record every 0.1 s

    std::cout << "=== Quaternion Feedback Regulator Simulation (Wie, Weiss, & Arapostathis, 1989) ===\n";
    std::cout << std::fixed << std::setprecision(4);
    std::cout << "Initial Quaternion q(0): [" << q0[0] << ", " << q0[1] << ", " << q0[2] << ", " << q0[3]
              << "]  (Eigenangle = " << eigenangleDeg(qe0) << " deg)\n";
    std::cout << "Target  Quaternion qc  : [" << qc[0] << ", " << qc[1] << ", " << qc[2] << ", " << qc[3] << "]\n\n";

    std::cout << std::left << std::setw(8) << "Case"
              << std::setw(18) << "Gain Formula"
              << std::setw(24) << "diag(K1, K2, K3)"
              << std::setw(16) << "Final Phi (deg)"
              << "Max Eigenaxis Dev\n";
    std::cout << std::string(84, '-') << "\n";

    for (auto& c : cases) {
        State s{q0, w0};
        double max_dev = 0.0;

        for (int step = 0; step <= steps; ++step) {
            double t = step * dt;
            Quat qe = errorQuaternion(s.q, qc);
            Vec3 u = computeControl(s, qc, Jn, c.K, c.D, c.mu, sign_q4e0);

            // Measure perpendicular distance from ideal straight line q(t) = c_q(t) * q(0)
            double q_norm = std::sqrt(s.q[0]*s.q[0] + s.q[1]*s.q[1] + s.q[2]*s.q[2]);
            double q0_norm = std::sqrt(q0[0]*q0[0] + q0[1]*q0[1] + q0[2]*q0[2]);
            if (q_norm > 1e-6) {
                double proj = (s.q[0]*q0[0] + s.q[1]*q0[1] + s.q[2]*q0[2]) / q0_norm;
                double perp = std::sqrt(std::max(0.0, q_norm * q_norm - proj * proj));
                max_dev = std::max(max_dev, perp);
            }

            if (step % record_stride == 0) {
                c.history.push_back({t, s.q, s.w, u, eigenangleDeg(qe)});
            }

            if (step < steps) {
                s = rk4Step(s, dt, qc, J_true, J_true_inv, Jn, c.K, c.D, c.mu, sign_q4e0);
            }
        }

        const auto& last = c.history.back();
        char kbuf[48];
        std::snprintf(kbuf, sizeof(kbuf), "[%.1f, %.1f, %.1f]", c.K[0][0], c.K[1][1], c.K[2][2]);

        std::cout << std::left << std::setw(8) << c.name
                  << std::setw(18) << c.formula
                  << std::setw(24) << kbuf
                  << std::setw(16) << std::setprecision(4) << last.eigenangle_deg
                  << std::setprecision(4) << max_dev << "\n";
    }

    printAsciiConvergence(cases[3].history);

    const std::string svg_file = "attitude_response.svg";
    writeSVGPlot(svg_file, cases);
    std::cout << "\nSaved multi-panel vector plot to: " << svg_file << "\n";

    return 0;
}