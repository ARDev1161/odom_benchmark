#include "x500_covariance_attribution.hpp"
#include <Eigen/Core>
#include <sstream>
#include <string>

int main() {
    using Mat = Eigen::Matrix<double, 15, 15>;
    using Attribution = x500_covariance_diagnostic::Attribution<Mat>;
    Mat p = Mat::Identity(), f = Mat::Identity(), q = Mat::Identity();
    f(3, 12) = 2;
    p(3, 12) = p(12, 3) = 0.25;
    const Mat p1 = f*p*f.transpose()+q, p2 = f*p1*f.transpose()+q;
    Attribution good;
    good.observe(0, 1, p, f, q, p1);
    good.observe(1, 2, p1, f, q, p2);
    std::ostringstream out;
    if (!good.report(out)) return 1;
    const auto result = out.str();
    for (const char* field : {"position_index=3 total=25", "gyro_bias=16", "initial_cross=2", "accumulated_process=6"})
        if (result.find(field) == std::string::npos) return 2;

    Attribution gap;
    gap.observe(0, 1, p, f, q, p1);
    gap.observe(2, 3, p1, f, q, p2);
    if (gap.report(out)) return 3;
    Attribution nonconservative;
    nonconservative.observe(0, 1, p, f, q, p2);
    if (nonconservative.report(out)) return 4;
    Attribution correction;
    correction.observe(0, 1, p, f, q, p1);
    correction.observe(1, 2, p, f, q, p1);
    if (correction.report(out)) return 5;
}
