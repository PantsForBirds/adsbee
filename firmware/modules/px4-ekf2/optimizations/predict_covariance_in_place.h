// sym::PredictCovariance (python/ekf_derivation/generated/predict_covariance.h) computed in place, block by block.
//
// SymForce writes res = F P F^T + Q as straight-line code over all 24x24 entries, too big for the instruction cache.
// F differs from the identity only in rows 0..8 (rotation, velocity, position), all non-zeros in columns 0..14, so
// with A = F P (rows 0..8):
//   res(i, j) = A(i, j)                    i <= 8 < j
//   res(i, j) = A(i, j) + A(i, j - 3) dt   i <= j, 6 <= j <= 8
//   res(i, j) = SymForce's expression      i <= j <= 5 (includes Q)
//   res(i, j) = P(i, j)                    9 <= i <= j
// Every sum keeps SymForce's terms and order (predict_covariance_blocks.h), so the upper triangle is bit-identical
// (the host test checks it). The lower triangle is left as it was (upstream zeroes it): Ekf::predictCovariance
// mirrors the upper one.
#pragma once

#include <matrix/math.hpp>

namespace adsbee_cov {

template <typename Scalar>
void PredictCovarianceInPlace(const matrix::Matrix<Scalar, 25, 1>& state, matrix::Matrix<Scalar, 24, 24>& P,
                              const matrix::Matrix<Scalar, 3, 1>& accel, const matrix::Matrix<Scalar, 3, 1>& accel_var,
                              const Scalar gyro_var, const Scalar dt) {
#include "predict_covariance_blocks.h"

    // A = F P for rows 0..8. Column c of A reads only column c of P, so A(0..8, 9..23) is written over P directly.
    Scalar A[9][9];

    for (unsigned c = 0; c < 24; c++) {
        const Scalar a0 = COV_HAND_FROW_0(P, c);
        const Scalar a1 = COV_HAND_FROW_1(P, c);
        const Scalar a2 = COV_HAND_FROW_2(P, c);
        const Scalar a3 = COV_HAND_FROW_3(P, c);
        const Scalar a4 = COV_HAND_FROW_4(P, c);
        const Scalar a5 = COV_HAND_FROW_5(P, c);
        const Scalar a6 = COV_HAND_FROW_6(P, c);
        const Scalar a7 = COV_HAND_FROW_7(P, c);
        const Scalar a8 = COV_HAND_FROW_8(P, c);

        if (c < 9) {
            // P(0..8, c) is still read by the other columns of the 9x9 block.
            A[0][c] = a0; A[1][c] = a1; A[2][c] = a2; A[3][c] = a3; A[4][c] = a4;
            A[5][c] = a5; A[6][c] = a6; A[7][c] = a7; A[8][c] = a8;
        } else {
            P(0, c) = a0; P(1, c) = a1; P(2, c) = a2; P(3, c) = a3; P(4, c) = a4;
            P(5, c) = a5; P(6, c) = a6; P(7, c) = a7; P(8, c) = a8;
        }
    }

    // A(i, m): columns 0..8 from the temporary, 9..14 from P (already overwritten with A).
#define COV_HAND_A(i, m) ((m) < 9 ? A[i][(m) < 9 ? (m) : 0] : P(i, m))
#define COV_HAND_A0(m)   COV_HAND_A(0, m)
#define COV_HAND_A1(m)   COV_HAND_A(1, m)
#define COV_HAND_A2(m)   COV_HAND_A(2, m)
#define COV_HAND_A3(m)   COV_HAND_A(3, m)
#define COV_HAND_A4(m)   COV_HAND_A(4, m)
#define COV_HAND_A5(m)   COV_HAND_A(5, m)
#define COV_HAND_R(i, j) P(i, j)

    // Position columns 6..8.
    for (unsigned j = 6; j < 9; j++) {
        for (unsigned i = 0; i <= j; i++) {
            P(i, j) = A[i][j] + A[i][j - 3] * dt;
        }
    }

    // Rotation/velocity 6x6 block.
    COV_HAND_BLOCK66(COV_HAND_R)

#undef COV_HAND_R
#undef COV_HAND_A0
#undef COV_HAND_A1
#undef COV_HAND_A2
#undef COV_HAND_A3
#undef COV_HAND_A4
#undef COV_HAND_A5
#undef COV_HAND_A
#undef COV_HAND_FROW_0
#undef COV_HAND_FROW_1
#undef COV_HAND_FROW_2
#undef COV_HAND_FROW_3
#undef COV_HAND_FROW_4
#undef COV_HAND_FROW_5
#undef COV_HAND_FROW_6
#undef COV_HAND_FROW_7
#undef COV_HAND_FROW_8
#undef COV_HAND_BLOCK66
}

}  // namespace adsbee_cov
