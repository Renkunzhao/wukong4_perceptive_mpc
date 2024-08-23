#include <iostream>
#include <Eigen/Dense>
#include <vector>

using namespace Eigen;

void printMat(MatrixXd& matrix) {std::cout << "Matrix:" << std::endl << matrix << std::endl;}
void printMat(MatrixXf& matrix) {std::cout << "Matrix:" << std::endl << matrix << std::endl;}
void printMat(VectorXd& matrix) {std::cout << "Matrix:" << std::endl << matrix << std::endl;}
void printMat(VectorXf& matrix) {std::cout << "Matrix:" << std::endl << matrix << std::endl;}

void printMat(const double* data, int rows, int cols) {
    Map<const MatrixXd> mat(data, rows, cols);
    std::cout << "Matrix (" << rows << "x" << cols << "):" << std::endl << mat << std::endl;
}

int main() {
    MatrixXd m = MatrixXd::Random(3, 3);
    printMat(m);

    VectorXd v = VectorXd::Random(3);
    printMat(v);

    return 0;
}
