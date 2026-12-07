#include "revisit_solve.h"

#include <Eigen/SparseCholesky>

#include <algorithm>

struct RevisitSolver::Sparse
{
    Eigen::SparseMatrix<double> N;
    Eigen::SimplicialLLT<Eigen::SparseMatrix<double>, Eigen::Lower, Eigen::AMDOrdering<int>> llt;
};

RevisitSolver::RevisitSolver(const std::vector<const RevisitNormal *> &parts, int n, int dense_max_unknowns) : n_(n), sparse_(n > dense_max_unknowns)
{
    if (!sparse_)
    {
        dense_ = 1e-3 * Eigen::MatrixXd::Identity(n, n);
        for (const RevisitNormal *p : parts)
            dense_ += p->dense();
        llt_.compute(dense_);
        ok_ = llt_.info() == Eigen::Success;
        matrix_entries_ = static_cast<std::size_t>(n) * static_cast<std::size_t>(n);
        factor_entries_ = static_cast<std::size_t>(n) * static_cast<std::size_t>(n + 1) / 2;
        return;
    }
    sp_ = std::make_unique<Sparse>();
    std::vector<Eigen::Triplet<double>> tr;
    for (int i = 0; i < n; i++)
        tr.emplace_back(i, i, 1e-3);
    for (const RevisitNormal *p : parts)
    {
        const Eigen::SparseMatrix<double> S = p->sparse();
        for (int k = 0; k < S.outerSize(); k++)
            for (Eigen::SparseMatrix<double>::InnerIterator it(S, k); it; ++it)
                tr.emplace_back(static_cast<int>(it.row()), static_cast<int>(it.col()), it.value());
    }
    sp_->N.resize(n, n);
    sp_->N.setFromTriplets(tr.begin(), tr.end());
    sp_->N.makeCompressed();
    matrix_entries_ = static_cast<std::size_t>(sp_->N.nonZeros());
    sp_->llt.compute(sp_->N);
    ok_ = sp_->llt.info() == Eigen::Success;
    if (ok_)
    {
        const Eigen::SparseMatrix<double> L = sp_->llt.matrixL();
        factor_entries_ = static_cast<std::size_t>(L.nonZeros());
    }
}

RevisitSolver::~RevisitSolver() = default;

Eigen::MatrixXd RevisitSolver::solve(const Eigen::MatrixXd &b) const
{
    if (!sparse_)
        return llt_.solve(b);
    return sp_->llt.solve(b);
}

std::vector<Eigen::Matrix<double, 6, 6>> RevisitSolver::inverse_blocks(int K, int batch) const
{
    std::vector<Eigen::Matrix<double, 6, 6>> out(static_cast<std::size_t>(K));
    if (!sparse_)
    {
        const Eigen::MatrixXd inv = llt_.solve(Eigen::MatrixXd::Identity(n_, n_));
        for (int q = 0; q < K; q++)
            out[static_cast<std::size_t>(q)] = inv.block<6, 6>(6 * q, 6 * q);
        return out;
    }
    for (int q0 = 0; q0 < K; q0 += batch)
    {
        const int q1 = std::min(K, q0 + batch);
        Eigen::MatrixXd E = Eigen::MatrixXd::Zero(n_, 6 * (q1 - q0));
        for (int c = 0; c < 6 * (q1 - q0); c++)
            E(6 * q0 + c, c) = 1.0;
        const Eigen::MatrixXd X = sp_->llt.solve(E);
        for (int q = q0; q < q1; q++)
            out[static_cast<std::size_t>(q)] = X.block<6, 6>(6 * q, 6 * (q - q0));
    }
    return out;
}

std::vector<Eigen::Matrix<double, 6, 6>> revisit_diagonal_blocks(const RevisitNormal &part, int K)
{
    std::vector<Eigen::Matrix<double, 6, 6>> out(static_cast<std::size_t>(K));
    for (int q = 0; q < K; q++)
        out[static_cast<std::size_t>(q)] = part.block_at(q, q);
    return out;
}
