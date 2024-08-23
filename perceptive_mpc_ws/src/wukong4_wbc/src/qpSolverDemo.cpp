#include <iostream>

#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <osqp/osqp.h>
#include <qpOASES.hpp>

using namespace Eigen;

int main( )
{
    int nx, nc;        // number of decision vector x, number of constraints
    MatrixXd P;
    Matrix<double, Dynamic, Dynamic, RowMajor> A;
    VectorXd q, l, u;

    P.resize(2,2);
    A.resize(3,2);
    q.resize(2);
    l.resize(3);
    u.resize(3);

    P << 1.0, 0.0, 0.0, 0.5;
    A <<    1.0, 1.0,
            1.0, 0.0,
            0.0, 1.0;
    q << 1.5, 1.0;
    l << -1.0, 0.5, -2.0;
    u << 2.0, 5.0, 2.0;

    nx = P.rows();
    nc = A.rows();

    Eigen::SparseMatrix<double> P_sparse = P.sparseView();
    Eigen::SparseMatrix<double> A_sparse = A.sparseView();
    OSQPCscMatrix* P_osqp = (OSQPCscMatrix*)malloc(sizeof(OSQPCscMatrix));
    OSQPCscMatrix* A_osqp = (OSQPCscMatrix*)malloc(sizeof(OSQPCscMatrix));
    csc_set_data(A_osqp, nc, nx, A_sparse.nonZeros(), A_sparse.valuePtr(), A_sparse.innerIndexPtr(), A_sparse.outerIndexPtr());
    csc_set_data(P_osqp, nx, nx, P_sparse.nonZeros(), P_sparse.valuePtr(), P_sparse.innerIndexPtr(), P_sparse.outerIndexPtr());

    /* Solver, settings, matrices */
    OSQPSolver   *solver;
    OSQPSettings *settings;
    /* Set default settings */
    settings = (OSQPSettings *)malloc(sizeof(OSQPSettings));
    if (settings) {
        osqp_set_default_settings(settings);
        settings->verbose = false; // 关闭打印
        settings->alpha = 1.0; /* Change alpha parameter */
    }
    /* Setup solver */
    auto exitflag = osqp_setup(&solver, P_osqp, q.data(), A_osqp, l.data(), u.data(), nc, nx, settings);
    if (!exitflag) exitflag = osqp_solve(solver);
    VectorXd tau = Map<VectorXd>(solver->solution->x, nx);
    std::cout << "[osqp]: tau " << tau.transpose() << std::endl;
    osqp_cleanup(solver);

	qpOASES::QProblem qpProblem(nx, nc);
	qpOASES::Options options;
    options.setToMPC();
    options.printLevel = qpOASES::PL_LOW;
	qpProblem.setOptions(options);
	int nWSR = 10;
    double* maxTime = new double(0.01);
	qpProblem.init( P.data(), q.data(), A.data(), nullptr, nullptr, l.data(), u.data(), nWSR, maxTime );
    qpProblem.getPrimalSolution(tau.data());
    std::cout << "[qpOASES]: tau " << tau.transpose() << std::endl;

}
