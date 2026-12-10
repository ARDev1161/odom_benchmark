#pragma once

#include <algorithm>
#include <cstdint>
#include <iomanip>
#include <ostream>

namespace x500_covariance_diagnostic {

// Diagnostic for a single uninterrupted, correction-free inertial replay.
// P_k = Phi P_0 Phi^T + W, with W <- F W F^T + Q.
// Never feed any reconstructed values back into the estimator.
template <class Matrix> struct Attribution {
    Matrix initial, phi, process, previous;
    std::int64_t first = 0, last = 0;
    std::size_t steps = 0;
    bool consistent = true;

    static double relative_error(const Matrix& a, const Matrix& b) {
        return (a - b).cwiseAbs().maxCoeff() / std::max(1.0, b.cwiseAbs().maxCoeff());
    }

    void observe(std::int64_t start, std::int64_t end, const Matrix& prior,
                 const Matrix& f, const Matrix& q, const Matrix& posterior) {
        if (!steps) {
            first = start;
            initial = prior;
            phi.setIdentity();
            process.setZero();
        } else if (start != last || relative_error(prior, previous) > 1e-12) {
            consistent = false;
        }
        last = end;
        ++steps;
        phi = (f * phi).eval();
        process = (f * process * f.transpose() + q).eval();
        previous = posterior;
    }

    bool report(std::ostream& out) const {
        const Matrix from_initial = phi * initial * phi.transpose();
        const Matrix reconstructed = from_initial + process;
        const double error = relative_error(reconstructed, previous);
        const bool validated = consistent && reconstructed.allFinite() && error < 1e-8;
        out << std::setprecision(17)
            << "X500_COVARIANCE_ATTRIBUTION valid=" << validated
            << " start_ns=" << first << " end_ns=" << last << " steps=" << steps
            << " relative_error=" << error;
        if (validated) {
            const char* names[] = {"attitude", "position", "velocity", "accel_bias", "gyro_bias"};
            for (int axis = 3; axis < 5; ++axis) {
                out << " position_index=" << axis << " total=" << previous(axis, axis);
                double blocks = 0;
                for (int b = 0; b < 5; ++b) {
                    const auto a = phi.template block<1, 3>(axis, 3*b);
                    const double v = (a * initial.template block<3, 3>(3*b, 3*b) *
                                      a.transpose())(0, 0);
                    blocks += v;
                    out << ' ' << names[b] << '=' << v;
                }
                out << " initial_cross=" << (from_initial(axis, axis) - blocks)
                    << " accumulated_process=" << process(axis, axis);
            }
        }
        out << '\n';
        return validated;
    }
};

}  // namespace x500_covariance_diagnostic
