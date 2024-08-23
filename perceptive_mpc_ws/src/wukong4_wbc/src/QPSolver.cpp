#include "wukong4_wbc/QPSolver.h"

void QPSolver::updateQPMatrix(const MatrixXd& P, const VectorXd& q,
                              const MatrixXd& A, const VectorXd& l, const VectorXd& u){
    // P_.resize(2,2);
    // A_.resize(3,2);
    // q_.resize(2);
    // l_.resize(3);
    // u_.resize(3);

    // P_ << 1.0, 0.0, 0.0, 0.5;
    // A_ <<   1.0, 1.0,
    //         1.0, 0.0,
    //         0.0, 1.0;
    // q_ << 1.5, 1.0;
    // l_ << -1.0, 0.5, -2.0;
    // u_ << 2.0, 5.0, 2.0;
    P_ = P;
    q_ = q;
    A_ = A;
    l_ = l;
    u_ = u;

    nx_ = P_.rows();
    nc_ = A_.rows();
}

VectorXd QPSolver::solveQP(){
    switch (qpSolver_) {
        case Type::osqp_Solver:
            return osqpSolve();
        case Type::qpOASES_Solver:
            return qpOASES_Solve();
        default:
            std::cout << "Unknown solver." << std::endl;
            return VectorXd::Zero(nx_);
    }
}

VectorXd QPSolver::osqpSolve(){
    Eigen::SparseMatrix<double> P_sparse = P_.triangularView<Upper>().toDenseMatrix().sparseView();
    Eigen::SparseMatrix<double> A_sparse = A_.sparseView();
    OSQPCscMatrix* P_osqp = (OSQPCscMatrix*)malloc(sizeof(OSQPCscMatrix));
    OSQPCscMatrix* A_osqp = (OSQPCscMatrix*)malloc(sizeof(OSQPCscMatrix));
    csc_set_data(A_osqp, nc_, nx_, A_sparse.nonZeros(), A_sparse.valuePtr(), A_sparse.innerIndexPtr(), A_sparse.outerIndexPtr());
    csc_set_data(P_osqp, nx_, nx_, P_sparse.nonZeros(), P_sparse.valuePtr(), P_sparse.innerIndexPtr(), P_sparse.outerIndexPtr());

    /* Solver, settings, matrices */
    OSQPSolver   *solver;
    OSQPSettings *settings;
    /* Set default settings */
    settings = (OSQPSettings *)malloc(sizeof(OSQPSettings));
    if (settings) {
        osqp_set_default_settings(settings);
        settings->verbose = verbose_; // 关闭打印
        settings->alpha = 1.0; /* Change alpha parameter */
    }
    /* Setup solver */
    auto exitflag = osqp_setup(&solver, P_osqp, q_.data(), A_osqp, l_.data(), u_.data(), nc_, nx_, settings);
    if (!exitflag) exitflag = osqp_solve(solver);
    if(strcmp(solver->info->status, "solved") == 0){
        VectorXd x = Map<VectorXd>(solver->solution->x, nx_);
        if(verbose_) std::cout << "[osqp] x: " << x.transpose() << std::endl;
        osqp_cleanup(solver);
        return x;
    }
    else{
        std::cerr << "[ERROR] solve qp failed." << std::endl;
        return VectorXd::Zero(nx_);
    }
}

VectorXd QPSolver::qpOASES_Solve(){
	qpOASES::QProblem qpProblem(nx_, nc_);
	qpOASES::Options options;
    options.setToMPC();
    options.printLevel = verbose_ ? qpOASES::PL_HIGH : qpOASES::PL_LOW;
	qpProblem.setOptions(options);
	int nWSR = 100;
    double* maxTime = new double(0.01);
	auto returnvalue = qpProblem.init( P_.data(), q_.data(), A_.data(), nullptr, nullptr, l_.data(), u_.data(), nWSR, maxTime );
    if(returnvalue == qpOASES::SUCCESSFUL_RETURN){
        VectorXd x(nx_);
        qpProblem.getPrimalSolution(x.data());
        if(verbose_) std::cout << "[qpOASES] x: " << x.transpose() << std::endl;
        return x;
    }
    else{
        std::cerr << "[ERROR] solve qp failed." << std::endl;
        return VectorXd::Zero(nx_);
    }
}