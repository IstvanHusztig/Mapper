#include <doctest/doctest.h>

#include "revisit_solve.h"
#include "revisit_terms.h"

#include <algorithm>
#include <random>
#include <vector>

// The revisit fit's solve (change passage-fit-stage, task 5.3) on made-up systems: the dense and the sparse Cholesky
// agree, a system above the dense size is solved sparse, the knots' blocks by solves equal the full inverse's. The
// Python has no case of its own for these (its RowsInChunks and LocalCap cases test other parts).

namespace
{
    // a made-up normal matrix of the fit's shape: K knots of 6 unknowns, neighbours tied, pairs of knots of the way out
    // and the way back (as the pairs of another visit of an out-and-back walk), a tail of `extra` unknowns tied to every tenth knot (the bias, the offset)
    std::vector<RevisitNormal> made_up(int K, int extra, unsigned seed)
    {
        const int n = 6 * K + extra;
        std::mt19937_64 rng(seed);
        std::normal_distribution<double> nd(0.0, 1.0);
        std::uniform_int_distribution<int> any(0, K - 1), jitter(-3, 3);
        RevisitNormal near(n), far(n), tail(n);
        int cols[12];
        double vals[12];
        for (int q = 0; q + 1 < K; q++)
            for (int r = 0; r < 4; r++)
            {
                for (int c = 0; c < 6; c++)
                {
                    cols[c] = 6 * q + c;
                    cols[6 + c] = 6 * (q + 1) + c;
                    vals[c] = nd(rng);
                    vals[6 + c] = nd(rng);
                }
                near.add(cols, vals, 12, nd(rng), 1.0 + 0.1 * r);
            }
        for (int x = 0; x < 3 * K; x++)
        {
            const int a = any(rng), b = std::clamp(K - 1 - a + jitter(rng), 0, K - 1);
            for (int c = 0; c < 6; c++)
            {
                cols[c] = 6 * a + c;
                cols[6 + c] = 6 * b + c;
                vals[c] = nd(rng);
                vals[6 + c] = -vals[c];
            }
            far.add(cols, vals, 12, nd(rng), 50.0);
        }
        for (int e = 0; e < extra; e++)
            for (int q = 0; q < K; q += 10)
            {
                const int c2[2] = {6 * K + e, 6 * q + e % 6};
                const double v2[2] = {nd(rng), nd(rng)};
                tail.add(c2, v2, 2, nd(rng), 2.0);
            }
        return {near, far, tail};
    }

    std::vector<const RevisitNormal *> pointers(const std::vector<RevisitNormal> &parts)
    {
        std::vector<const RevisitNormal *> out;
        for (const RevisitNormal &p : parts)
            out.push_back(&p);
        return out;
    }
} // namespace

TEST_CASE("revisit solve: the dense and the sparse Cholesky agree within 1e-10 relative")
{
    for (const unsigned seed : {1u, 2u, 3u})
    {
        const std::vector<RevisitNormal> parts = made_up(200, 9, seed);
        const int n = parts[0].n();
        Eigen::VectorXd g = Eigen::VectorXd::Zero(n);
        for (const RevisitNormal &p : parts)
            g += p.gradient();
        const RevisitSolver dense(pointers(parts), n, 12000);
        const RevisitSolver sparse(pointers(parts), n, n - 1);
        REQUIRE(dense.ok());
        REQUIRE(sparse.ok());
        CHECK_FALSE(dense.sparse());
        CHECK(sparse.sparse());
        const Eigen::VectorXd a = dense.solve(g), b = sparse.solve(g);
        CHECK((a - b).norm() <= 1e-10 * a.norm());
        // the solution solves N x = g
        CHECK((dense.dense_matrix() * a - g).norm() <= 1e-10 * g.norm());
        CHECK(sparse.factor_entries() > 0);
        CHECK(sparse.matrix_entries() < static_cast<std::size_t>(n) * static_cast<std::size_t>(n));
    }
}

TEST_CASE("revisit solve: a system above the dense size is solved sparse")
{
    const std::vector<RevisitNormal> parts = made_up(2100, 75, 4); // 12675 unknowns, above the default 12000
    const int n = parts[0].n();
    REQUIRE(n > RevisitRule{}.dense_max_unknowns);
    const RevisitSolver s(pointers(parts), n, RevisitRule{}.dense_max_unknowns);
    REQUIRE(s.ok());
    CHECK(s.sparse());
    CHECK(s.dense_matrix().size() == 0);
    Eigen::VectorXd g = Eigen::VectorXd::Zero(n);
    for (const RevisitNormal &p : parts)
        g += p.gradient();
    const Eigen::VectorXd x = s.solve(g);
    // N x = g, with N as the solver built it: 1e-3 I plus the parts
    Eigen::VectorXd Nx = 1e-3 * x;
    for (const RevisitNormal &p : parts)
        Nx += p.times(x);
    CHECK((Nx - g).norm() <= 1e-10 * g.norm());
}

TEST_CASE("revisit solve: the knots' blocks by solves equal the full inverse's")
{
    const std::vector<RevisitNormal> parts = made_up(150, 6, 5);
    const int n = parts[0].n();
    const RevisitSolver dense(pointers(parts), n, 12000);
    const RevisitSolver sparse(pointers(parts), n, 0);
    const Eigen::MatrixXd inv = dense.dense_matrix().inverse();
    const std::vector<Eigen::Matrix<double, 6, 6>> a = dense.inverse_blocks(150), b = sparse.inverse_blocks(150, 64);
    double worst = 0.0, scale = 0.0;
    for (int q = 0; q < 150; q++)
    {
        const Eigen::Matrix<double, 6, 6> full = inv.block<6, 6>(6 * q, 6 * q);
        scale = std::max(scale, full.norm());
        worst = std::max(worst, std::max((a[static_cast<std::size_t>(q)] - full).norm(), (b[static_cast<std::size_t>(q)] - full).norm()));
    }
    CHECK(worst <= 1e-10 * scale);
    // a source's diagonal blocks are those of its matrix
    const std::vector<Eigen::Matrix<double, 6, 6>> d = revisit_diagonal_blocks(parts[0], 150);
    const Eigen::MatrixXd D = parts[0].dense();
    for (int q = 0; q < 150; q += 17)
        CHECK((d[static_cast<std::size_t>(q)] - D.block<6, 6>(6 * q, 6 * q)).norm() == 0.0);
}

TEST_CASE("revisit solve: a matrix that is not positive definite is reported, not solved")
{
    RevisitNormal bad(6);
    const int col = 0;
    const double v = 1.0;
    bad.add(&col, &v, 1, 0.0, -1.0); // a negative weight: the diagonal goes below zero
    CHECK_FALSE(RevisitSolver({&bad}, 6, 12000).ok());
    CHECK_FALSE(RevisitSolver({&bad}, 6, 0).ok());
}
