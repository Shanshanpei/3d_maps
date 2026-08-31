static bool eigen_did_assert = false;
#define eigen_assert(X)                                                                \
  if (!eigen_did_assert && !(X)) {                                                     \
    std::cout << "### Assertion raised in " << __FILE__ << ":" << __LINE__ << ":\n" #X \
              << "\n### The following would happen without assertions:\n";             \
    eigen_did_assert = true;                                                           \
  }

#include <iostream>
#include <cassert>
#include <Eigen/Dense>
#include <Eigen/Sparse>

using namespace Eigen;
using namespace std;

int main(int, char**) {
  cout.precision(3);
// intentionally remove indentation of snippet
{
// SPDX-FileCopyrightText: The Eigen Authors
// SPDX-License-Identifier: MPL-2.0

MatrixXf M1(3, 3);  // Column-major storage
M1 << 1, 2, 3, 4, 5, 6, 7, 8, 9;

cout << "v1:" << endl << M1.reshaped().transpose() << endl;

Matrix<float, Dynamic, Dynamic, RowMajor> M2(M1);
cout << "v2:" << endl << M2.reshaped<AutoOrder>().transpose() << endl;

}
  return 0;
}
