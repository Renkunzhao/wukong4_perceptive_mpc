#include <iostream>

#include <Eigen/Dense>
#include <Eigen/Sparse>

#include <osqp/osqp.h>
#include <qpOASES.hpp>

using namespace Eigen;

class QPSolver{
public:
    enum Type {
      osqp_Solver = 0,
      qpOASES_Solver = 1
    };
    QPSolver(Type solver = osqp_Solver, bool verbose = false) : qpSolver_(solver), verbose_(verbose) {}
    void updateQPMatrix(const MatrixXd& P, const VectorXd& q,
                        const MatrixXd& A, const VectorXd& l, const VectorXd& u);
    VectorXd solveQP();

private:
    VectorXd osqpSolve();
    VectorXd qpOASES_Solve();
    // standard QP Matrix
    int nx_, nc_;                                          // number of decision vector x, number of constraints
    Matrix<double, Dynamic, Dynamic, RowMajor> P_, A_;     // qpOASES 默认要求RowMajor
    VectorXd q_, l_, u_;

    // option
    Type qpSolver_;
    bool verbose_;                                       // true for print
};
