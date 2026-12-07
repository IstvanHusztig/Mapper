#pragma once

// The revisit fit's solve (change passage-fit-stage, design D4, D8): an update's normal matrix, 1e-3 on the diagonal
// plus every source's part, solved dense (Cholesky) up to `dense_max_unknowns` unknowns and sparse above (Eigen's
// simplicial Cholesky, approximate minimum degree ordering); the sigmas at the end from the full inverse (dense) or the
// knots' 6 x 6 diagonal blocks of the inverse by solves (sparse). The Python fit (tools/revisit_fit.py) solves with
// numpy's general dense solve and SuperLU: the results agree to rounding, not bit for bit (design D4).

#include "revisit_terms.h"

#include <Eigen/Dense>
#include <Eigen/Sparse>

#include <memory>
#include <vector>

class RevisitSolver
{
public:
    // N = 1e-3 I + the parts, added in their order
    RevisitSolver(const std::vector<const RevisitNormal *> &parts, int n, int dense_max_unknowns);
    ~RevisitSolver();
    RevisitSolver(const RevisitSolver &) = delete;
    RevisitSolver &operator=(const RevisitSolver &) = delete;

    bool sparse() const { return sparse_; }
    // false: the matrix is not positive definite (the factor failed)
    bool ok() const { return ok_; }
    int n() const { return n_; }
    // N^-1 b, b (n) or (n, k)
    Eigen::MatrixXd solve(const Eigen::MatrixXd &b) const;
    // entries of the matrix and of its factor (the sparse solve; the dense: n^2 and n (n + 1) / 2)
    std::size_t matrix_entries() const { return matrix_entries_; }
    std::size_t factor_entries() const { return factor_entries_; }
    // the first K diagonal blocks of 6 unknowns of N^-1: from the full inverse (dense) or by solves for `batch` knots at a
    // time (sparse; the full inverse is never formed)
    std::vector<Eigen::Matrix<double, 6, 6>> inverse_blocks(int K, int batch = 256) const;
    // the dense matrix (the dense solve only)
    const Eigen::MatrixXd &dense_matrix() const { return dense_; }

private:
    int n_ = 0;
    bool sparse_ = false, ok_ = false;
    std::size_t matrix_entries_ = 0, factor_entries_ = 0;
    Eigen::MatrixXd dense_;
    Eigen::LLT<Eigen::MatrixXd> llt_;
    struct Sparse;
    std::unique_ptr<Sparse> sp_;
};

// the first K diagonal blocks of 6 unknowns of a source's matrix (diagonal_blocks of the Python)
std::vector<Eigen::Matrix<double, 6, 6>> revisit_diagonal_blocks(const RevisitNormal &part, int K);
