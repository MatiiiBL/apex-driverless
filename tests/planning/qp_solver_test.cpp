#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <Eigen/Cholesky>
#include <gtest/gtest.h>

#include "apex/core/rng.hpp"
#include "apex/planning/qp.hpp"

namespace apex::planning {
namespace {

using Eigen::MatrixXd;
using Eigen::VectorXd;

constexpr double kInf = std::numeric_limits<double>::infinity();

MatrixXd random_spd(Eigen::Index n, Rng& rng) {
    MatrixXd M(n, n);
    for (Eigen::Index i = 0; i < n; ++i) {
        for (Eigen::Index j = 0; j < n; ++j) M(i, j) = rng.normal();
    }
    return M.transpose() * M + 0.1 * MatrixXd::Identity(n, n);
}

TEST(QpSolver, UnconstrainedIsTheLinearSolve) {
    Rng rng(1);
    QpProblem qp;
    qp.P = random_spd(8, rng);
    qp.q = VectorXd(8);
    for (Eigen::Index i = 0; i < 8; ++i) qp.q[i] = rng.normal();
    const QpResult result = solve_qp(qp);
    ASSERT_EQ(result.status, QpStatus::Solved);
    const VectorXd expected = qp.P.ldlt().solve(-qp.q);
    EXPECT_LT((result.x - expected).lpNorm<Eigen::Infinity>(), 1e-9);
    EXPECT_LE(result.iterations, 2U);
}

// min 1/2 |x - c|^2 over a box is the projection of c onto the box.
TEST(QpSolver, SeparableQuadraticIsTheProjectionOntoTheBox) {
    const Eigen::Index n = 6;
    QpProblem qp;
    qp.P = MatrixXd::Identity(n, n);
    VectorXd c(n);
    c << -3.0, -0.5, 0.0, 0.7, 2.0, 9.0;
    qp.q = -c;
    qp.lower = VectorXd::Constant(n, -1.0);
    qp.upper = VectorXd::Constant(n, 1.0);
    qp.upper[5] = kInf;  // one side unbounded
    const QpResult result = solve_qp(qp);
    ASSERT_EQ(result.status, QpStatus::Solved);
    VectorXd expected(n);
    expected << -1.0, -0.5, 0.0, 0.7, 1.0, 9.0;
    EXPECT_LT((result.x - expected).lpNorm<Eigen::Infinity>(), 1e-7);
}

// With P = 0 the problem is a linear program over the box: every variable goes to the bound its
// cost pushes it to.
TEST(QpSolver, LinearObjectiveGoesToTheCorner) {
    const Eigen::Index n = 5;
    QpProblem qp;
    qp.P = MatrixXd::Zero(n, n);
    qp.q = VectorXd(n);
    qp.q << 1.0, -2.0, 0.5, -0.1, 3.0;
    qp.lower = VectorXd::Constant(n, -2.0);
    qp.upper = VectorXd::Constant(n, 3.0);
    const QpResult result = solve_qp(qp);
    ASSERT_EQ(result.status, QpStatus::Solved);
    for (Eigen::Index i = 0; i < n; ++i) {
        EXPECT_NEAR(result.x[i], qp.q[i] > 0.0 ? -2.0 : 3.0, 1e-7);
    }
}

// The projection of (cx, cy) onto {x + y <= 1, y >= 0}: min (x - cx)^2 + (y - cy)^2.
QpProblem projection_onto_wedge(double cx, double cy) {
    QpProblem qp;
    qp.P = 2.0 * MatrixXd::Identity(2, 2);
    qp.q = VectorXd(2);
    qp.q << -2.0 * cx, -2.0 * cy;
    qp.lower = VectorXd(2);
    qp.lower << -kInf, 0.0;
    qp.G = MatrixXd::Ones(1, 2);
    qp.h = VectorXd::Ones(1);
    return qp;
}

// (3, -1) projects onto the corner (1, 0), where both constraints are active with multipliers
// 4 and 6: a nondegenerate solution, found to full precision.
TEST(QpSolver, InequalityRowsAndBoundsTogether) {
    const QpResult result = solve_qp(projection_onto_wedge(3.0, -1.0));
    ASSERT_EQ(result.status, QpStatus::Solved);
    EXPECT_NEAR(result.x[0], 1.0, 1e-8);
    EXPECT_NEAR(result.x[1], 0.0, 1e-8);
    EXPECT_NEAR(result.objective, 1.0 - 6.0, 1e-8);  // x^2 + y^2 - 6 x + 2 y at (1, 0)
}

// (3, 2) also projects onto (1, 0), but y >= 0 is active with a zero multiplier. There an
// interior-point method approaches the solution only like the square root of the duality gap
// (slack and multiplier both shrink like sqrt(mu)), so the point is precise to about
// sqrt(tolerance) while the objective keeps full precision.
TEST(QpSolver, DegenerateActiveConstraintKeepsTheObjectivePrecise) {
    const QpResult result = solve_qp(projection_onto_wedge(3.0, 2.0));
    ASSERT_EQ(result.status, QpStatus::Solved);
    EXPECT_NEAR(result.x[0], 1.0, 1e-4);
    EXPECT_NEAR(result.x[1], 0.0, 1e-4);
    EXPECT_NEAR(result.objective, 1.0 - 6.0, 1e-8);  // x^2 + y^2 - 6 x - 4 y at (1, 0)
}

// A 400-variable dense QP whose dual residual, measured against |q| alone, stalls at rounding
// level while the gap keeps shrinking until the Newton systems break down.
TEST(QpSolver, LargeDenseProblemConverges) {
    Rng rng(11);
    for (const Eigen::Index n : {25, 50, 100, 200, 400}) {
        const Eigen::Index m = n / 2;
        MatrixXd M(n, n);
        for (Eigen::Index i = 0; i < n; ++i) {
            for (Eigen::Index j = 0; j < n; ++j) M(i, j) = rng.normal();
        }
        QpProblem qp;
        qp.P = M.transpose() * M + 0.01 * MatrixXd::Identity(n, n);
        qp.q = VectorXd(n);
        qp.lower = VectorXd(n);
        qp.upper = VectorXd(n);
        for (Eigen::Index i = 0; i < n; ++i) {
            qp.q[i] = 5.0 * rng.normal();
            qp.lower[i] = -rng.uniform(0.2, 2.0);
            qp.upper[i] = rng.uniform(0.2, 2.0);
        }
        qp.G = MatrixXd(m, n);
        qp.h = VectorXd(m);
        for (Eigen::Index k = 0; k < m; ++k) {
            for (Eigen::Index j = 0; j < n; ++j) qp.G(k, j) = rng.normal();
            qp.h[k] = rng.uniform(0.0, 1.0);
        }
        const QpResult result = solve_qp(qp);
        EXPECT_EQ(result.status, QpStatus::Solved) << "n = " << n;
        EXPECT_LE(result.iterations, 20U) << "n = " << n;
    }
}

// Mehrotra's corrector alone can cycle on a well-conditioned, strictly convex problem: on this
// one x1 jumped between the ends of its box forever, at any iteration limit.
TEST(QpSolver, DoesNotCycleOnAStrictlyConvexBox) {
    const double scale = 82.907949475103067;
    QpProblem qp;
    qp.P = MatrixXd(3, 3);
    qp.P << 10.0, -2.0, 4.0, -2.0, 2.0, 0.0, 4.0, 0.0, 5.0;
    qp.P *= scale;
    qp.q = scale * Eigen::Vector3d(-1.0, 3.0, 3.0);
    qp.lower = Eigen::Vector3d(1.0, -1.0, 1.0);
    qp.upper = Eigen::Vector3d(kInf, 0.0, kInf);
    qp.G.resize(0, 3);
    const QpResult result = solve_qp(qp);
    ASSERT_EQ(result.status, QpStatus::Solved);
    EXPECT_LT((result.x - Eigen::Vector3d(1.0, -0.5, 1.0)).lpNorm<Eigen::Infinity>(), 1e-6);
}

TEST(QpSolver, SolvesRandomStrictlyConvexBoxes) {
    Rng rng(42);
    int unsolved = 0;
    std::size_t most_iterations = 0;
    for (int i = 0; i < 20000; ++i) {
        const double scale = std::pow(10.0, rng.uniform(-2.0, 2.0));
        QpProblem qp;
        qp.P = scale * random_spd(3, rng);
        qp.q = VectorXd(3);
        qp.lower = VectorXd(3);
        qp.upper = VectorXd(3);
        for (Eigen::Index j = 0; j < 3; ++j) {
            qp.q[j] = 5.0 * scale * rng.normal();
            const double inside = rng.normal();
            qp.lower[j] = inside - rng.uniform(0.1, 2.1);
            qp.upper[j] = inside + rng.uniform(0.1, 2.1);
        }
        qp.G.resize(0, 3);
        const QpResult result = solve_qp(qp);
        if (result.status != QpStatus::Solved) ++unsolved;
        most_iterations = std::max(most_iterations, result.iterations);
    }
    EXPECT_EQ(unsolved, 0);
    EXPECT_LT(most_iterations, 45U);  // well inside the limit of 50
}

// P only semidefinite, with a direction that neither P nor any bound or row constrains: the
// Newton matrix is singular along it, and its Cholesky needs a small diagonal shift. Then
// min 1/2 (x0 + x1 - 1)^2 has a line of minimizers, any of which will do. A variable in neither
// the objective nor a constraint may take any value, but the shift must not blow it up.
TEST(QpSolver, SemidefiniteProblemsWithFreeDirectionsAreSolved) {
    QpProblem line;
    line.P = MatrixXd::Ones(2, 2);
    line.q = -VectorXd::Ones(2);
    const QpResult on_line = solve_qp(line);
    ASSERT_EQ(on_line.status, QpStatus::Solved);
    EXPECT_NEAR(on_line.x.sum(), 1.0, 1e-9);
    EXPECT_NEAR(on_line.objective, -0.5, 1e-12);

    QpProblem idle;  // a linear program in x0 over [-2, 3]; x1 appears nowhere
    idle.P = MatrixXd::Zero(2, 2);
    idle.q = VectorXd(2);
    idle.q << 1.0, 0.0;
    idle.lower = VectorXd(2);
    idle.lower << -2.0, -kInf;
    idle.upper = VectorXd(2);
    idle.upper << 3.0, kInf;
    const QpResult lp = solve_qp(idle);
    ASSERT_EQ(lp.status, QpStatus::Solved);
    EXPECT_NEAR(lp.x[0], -2.0, 1e-7);
    EXPECT_TRUE(std::isfinite(lp.x[1]));
    EXPECT_LT(std::abs(lp.x[1]), 1.0);
}

TEST(QpSolver, InvalidBoundsAreReported) {
    QpProblem qp;
    qp.P = MatrixXd::Identity(2, 2);
    qp.q = VectorXd::Zero(2);
    qp.lower = VectorXd::Constant(2, 1.0);
    qp.upper = VectorXd::Constant(2, 0.0);
    EXPECT_EQ(solve_qp(qp).status, QpStatus::InvalidBounds);
}

TEST(QpSolver, InfeasibleRowsDoNotConverge) {
    QpProblem qp;
    qp.P = MatrixXd::Identity(1, 1);
    qp.q = VectorXd::Zero(1);
    qp.lower = VectorXd::Constant(1, 2.0);
    qp.G = MatrixXd::Ones(1, 1);
    qp.h = VectorXd::Constant(1, 1.0);  // x <= 1 and x >= 2
    EXPECT_EQ(solve_qp(qp).status, QpStatus::NotConverged);
}

TEST(QpSolver, DimensionMismatchThrows) {
    QpProblem qp;
    qp.P = MatrixXd::Identity(3, 3);
    qp.q = VectorXd::Zero(2);
    EXPECT_THROW((void)solve_qp(qp), std::invalid_argument);
    qp.q = VectorXd::Zero(3);
    qp.G = MatrixXd::Ones(2, 3);
    qp.h = VectorXd::Zero(1);
    EXPECT_THROW((void)solve_qp(qp), std::invalid_argument);
}

}  // namespace
}  // namespace apex::planning
