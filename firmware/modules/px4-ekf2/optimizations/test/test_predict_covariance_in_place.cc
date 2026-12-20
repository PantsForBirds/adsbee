#include <cmath>
#include <cstring>
#include <ekf_derivation/generated/predict_covariance.h>
#include <random>

#include "gtest/gtest.h"
#include "../predict_covariance_in_place.h"

// The in-place kernel must give upstream's upper triangle bit for bit and leave the lower triangle untouched.
TEST(PredictCovarianceInPlace, BitIdenticalToSymForce) {
    std::mt19937 rng(1);
    std::uniform_real_distribution<float> u(-1.f, 1.f);
    int num_differing = 0;

    for (int n = 0; n < 20000; n++) {
        matrix::Matrix<float, 25, 1> state;
        for (int i = 0; i < 25; i++) state(i, 0) = u(rng) * (i >= 4 && i < 10 ? 50.f : 1.f);
        // Quaternion near unit length as in the filter, every 4th case arbitrary.
        float q_norm_sq = 0.f;
        for (int i = 0; i < 4; i++) q_norm_sq += state(i, 0) * state(i, 0);
        if (n % 4) {
            for (int i = 0; i < 4; i++) state(i, 0) /= std::sqrt(q_norm_sq);
        }

        // Upstream reads both triangles: every 2nd P is asymmetric, magnitudes 1e-3 to 1e3.
        matrix::Matrix<float, 24, 24> P;
        for (int i = 0; i < 24; i++) {
            for (int j = 0; j < 24; j++) P(i, j) = u(rng) * std::pow(10.f, 3.f * u(rng));
        }
        if (n % 2) {
            for (int i = 0; i < 24; i++) {
                P(i, i) = std::fabs(P(i, i)) + 1.f;
                for (int j = 0; j < i; j++) P(i, j) = P(j, i);
            }
        }

        matrix::Matrix<float, 3, 1> accel, accel_var, gyro;
        for (int i = 0; i < 3; i++) {
            accel(i, 0) = 20.f * u(rng);
            accel_var(i, 0) = std::fabs(u(rng)) * (n % 3 ? 0.1f : 100.f);
            gyro(i, 0) = u(rng);
        }
        const float gyro_var = std::fabs(u(rng)) * 1e-3f;
        const float dt = (n % 5 ? 0.01f : 0.02f) * (1.f + 0.05f * u(rng));

        const matrix::Matrix<float, 24, 24> expected =
            sym::PredictCovariance(state, P, accel, accel_var, gyro, gyro_var, dt);
        matrix::Matrix<float, 24, 24> result = P;
        adsbee_cov::PredictCovarianceInPlace(state, result, accel, accel_var, gyro_var, dt);

        for (int i = 0; i < 24; i++) {
            for (int j = 0; j < 24; j++) {
                const float& want = j >= i ? expected(i, j) : P(i, j);
                if (std::memcmp(&want, &result(i, j), sizeof(float)) != 0) num_differing++;
            }
        }
    }
    EXPECT_EQ(num_differing, 0);
}
