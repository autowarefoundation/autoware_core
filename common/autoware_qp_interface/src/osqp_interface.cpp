// Copyright 2023 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "autoware/qp_interface/osqp_interface.hpp"

#include "autoware/qp_interface/osqp_csc_matrix_conv.hpp"

#include <rclcpp/rclcpp.hpp>

#include <iostream>
#include <memory>
#include <string>
#include <vector>

namespace
{
// Map an OSQP solver status value to its canonical string name. Kept with internal linkage
// (anonymous namespace) since it is an implementation detail of OSQPInterface::getStatus().
std::string status_to_string(c_int status_val)
{
  switch (status_val) {
    case OSQP_SOLVED:
      return "OSQP_SOLVED";
    case OSQP_SOLVED_INACCURATE:
      return "OSQP_SOLVED_INACCURATE";
    case OSQP_MAX_ITER_REACHED:
      return "OSQP_MAX_ITER_REACHED";
    case OSQP_PRIMAL_INFEASIBLE:
      return "OSQP_PRIMAL_INFEASIBLE";
    case OSQP_PRIMAL_INFEASIBLE_INACCURATE:
      return "OSQP_PRIMAL_INFEASIBLE_INACCURATE";
    case OSQP_DUAL_INFEASIBLE:
      return "OSQP_DUAL_INFEASIBLE";
    case OSQP_DUAL_INFEASIBLE_INACCURATE:
      return "OSQP_DUAL_INFEASIBLE_INACCURATE";
    case OSQP_SIGINT:
      return "OSQP_SIGINT";
    case OSQP_NON_CVX:
      return "OSQP_NON_CVX";
    case OSQP_UNSOLVED:
      return "OSQP_UNSOLVED";
#if defined(AUTOWARE_QP_INTERFACE_OSQP_1) || defined(OSQP_TIME_LIMIT_REACHED)
    case OSQP_TIME_LIMIT_REACHED:
      return "OSQP_TIME_LIMIT_REACHED";
#endif
    default:
      return "OSQP_UNKNOWN";
  }
}

#ifdef AUTOWARE_QP_INTERFACE_OSQP_1
// OSQP 1.x updates the settings of a solver in one call, so change one field of a copy.
template <typename Field, typename Value>
void updateSetting(OSQPSolver * solver, Field OSQPSettings::* field, const Value value)
{
  OSQPSettings settings = *solver->settings;
  settings.*field = static_cast<Field>(value);
  osqp_update_settings(solver, &settings);
}
#endif
}  // namespace

namespace autoware::qp_interface
{
OSQPInterface::OSQPInterface(
  const bool enable_warm_start, const int max_iteration, const c_float eps_abs,
  const c_float eps_rel, const bool polish, const bool verbose)
: QPInterface(enable_warm_start), work_{nullptr, OSQPWorkspaceDeleter}
{
  settings_ = std::make_unique<OSQPSettings>();
#ifndef AUTOWARE_QP_INTERFACE_OSQP_1
  data_ = std::make_unique<OSQPData>();
#endif

  if (settings_) {
    osqp_set_default_settings(settings_.get());
    settings_->alpha = 1.6;  // Change alpha parameter
    settings_->eps_rel = eps_rel;
    settings_->eps_abs = eps_abs;
    settings_->eps_prim_inf = 1.0E-4;
    settings_->eps_dual_inf = 1.0E-4;
    settings_->max_iter = max_iteration;
    settings_->verbose = verbose;
#ifdef AUTOWARE_QP_INTERFACE_OSQP_1
    settings_->warm_starting = enable_warm_start;
    settings_->polishing = polish;
#else
    settings_->warm_start = enable_warm_start;
    settings_->polish = polish;
#endif
  }
  exitflag_ = 0;
  // latest_work_info_ is value-initialized (all members zeroed) at its declaration. status_val == 0
  // is not a meaningful OSQP status, so explicitly set it to OSQP_UNSOLVED so that a pre-solve
  // getStatus()/isSolved() is deterministic and reports "not solved".
  latest_work_info_.status_val = OSQP_UNSOLVED;
}

OSQPInterface::OSQPInterface(
  const Eigen::MatrixXd & P, const Eigen::MatrixXd & A, const std::vector<double> & q,
  const std::vector<double> & l, const std::vector<double> & u, const bool enable_warm_start,
  const c_float eps_abs)
: OSQPInterface(enable_warm_start, OSQP_MAX_ITERATION, eps_abs)
{
  initializeProblem(P, A, q, l, u);
}

OSQPInterface::OSQPInterface(
  const CSC_Matrix & P, const CSC_Matrix & A, const std::vector<double> & q,
  const std::vector<double> & l, const std::vector<double> & u, const bool enable_warm_start,
  const c_float eps_abs)
: OSQPInterface(enable_warm_start, OSQP_MAX_ITERATION, eps_abs)
{
  initializeCSCProblemImpl(P, A, q, l, u);
}

OSQPInterface::~OSQPInterface()
{
#ifndef AUTOWARE_QP_INTERFACE_OSQP_1
  if (data_->P) free(data_->P);
  if (data_->A) free(data_->A);
#endif
}

void OSQPInterface::initializeProblemImpl(
  const Eigen::MatrixXd & P, const Eigen::MatrixXd & A, const std::vector<double> & q,
  const std::vector<double> & l, const std::vector<double> & u)
{
  CSC_Matrix P_csc = calCSCMatrixTrapezoidal(P);
  CSC_Matrix A_csc = calCSCMatrix(A);
  initializeCSCProblemImpl(P_csc, A_csc, q, l, u);
}

void OSQPInterface::initializeCSCProblemImpl(
  CSC_Matrix P_csc, CSC_Matrix A_csc, const std::vector<double> & q, const std::vector<double> & l,
  const std::vector<double> & u)
{
  param_n_ = static_cast<int>(q.size());

#ifdef AUTOWARE_QP_INTERFACE_OSQP_1
  const auto m = static_cast<OSQPInt>(l.size());
  OSQPCscMatrix P;
  OSQPCscMatrix_set_data(
    &P, param_n_, param_n_, static_cast<OSQPInt>(P_csc.vals_.size()), P_csc.vals_.data(),
    P_csc.row_idxs_.data(), P_csc.col_idxs_.data());
  OSQPCscMatrix A;
  OSQPCscMatrix_set_data(
    &A, m, param_n_, static_cast<OSQPInt>(A_csc.vals_.size()), A_csc.vals_.data(),
    A_csc.row_idxs_.data(), A_csc.col_idxs_.data());

  OSQPSolver * solver = nullptr;
  exitflag_ =
    osqp_setup(&solver, &P, q.data(), &A, l.data(), u.data(), m, param_n_, settings_.get());
  work_.reset(solver);
#else
  // Dynamic float arrays
  std::vector<double> q_tmp(q.begin(), q.end());
  std::vector<double> l_tmp(l.begin(), l.end());
  std::vector<double> u_tmp(u.begin(), u.end());
  double * q_dyn = q_tmp.data();
  double * l_dyn = l_tmp.data();
  double * u_dyn = u_tmp.data();

  /**********************
   * OBJECTIVE FUNCTION
   **********************/
  data_->m = static_cast<int>(l.size());

  /*****************
   * POPULATE DATA
   *****************/
  data_->n = param_n_;
  if (data_->P) free(data_->P);
  data_->P = csc_matrix(
    data_->n, data_->n, static_cast<c_int>(P_csc.vals_.size()), P_csc.vals_.data(),
    P_csc.row_idxs_.data(), P_csc.col_idxs_.data());
  data_->q = q_dyn;
  if (data_->A) free(data_->A);
  data_->A = csc_matrix(
    data_->m, data_->n, static_cast<c_int>(A_csc.vals_.size()), A_csc.vals_.data(),
    A_csc.row_idxs_.data(), A_csc.col_idxs_.data());
  data_->l = l_dyn;
  data_->u = u_dyn;

  // Setup workspace
  OSQPWorkspace * workspace;
  exitflag_ = osqp_setup(&workspace, data_.get(), settings_.get());
  work_.reset(workspace);
#endif
  work__initialized = true;
}

void OSQPInterface::OSQPWorkspaceDeleter(Workspace * ptr) noexcept
{
  if (ptr != nullptr) {
    osqp_cleanup(ptr);
  }
}

void OSQPInterface::updateEpsAbs(const double eps_abs)
{
  settings_->eps_abs = eps_abs;  // for default setting
  if (work__initialized) {
#ifdef AUTOWARE_QP_INTERFACE_OSQP_1
    updateSetting(work_.get(), &OSQPSettings::eps_abs, eps_abs);
#else
    osqp_update_eps_abs(work_.get(), eps_abs);  // for current work
#endif
  }
}

void OSQPInterface::updateEpsRel(const double eps_rel)
{
  settings_->eps_rel = eps_rel;  // for default setting
  if (work__initialized) {
#ifdef AUTOWARE_QP_INTERFACE_OSQP_1
    updateSetting(work_.get(), &OSQPSettings::eps_rel, eps_rel);
#else
    osqp_update_eps_rel(work_.get(), eps_rel);  // for current work
#endif
  }
}

void OSQPInterface::updateMaxIter(const int max_iter)
{
  settings_->max_iter = max_iter;  // for default setting
  if (work__initialized) {
#ifdef AUTOWARE_QP_INTERFACE_OSQP_1
    updateSetting(work_.get(), &OSQPSettings::max_iter, max_iter);
#else
    osqp_update_max_iter(work_.get(), max_iter);  // for current work
#endif
  }
}

void OSQPInterface::updateVerbose(const bool is_verbose)
{
  settings_->verbose = is_verbose;  // for default setting
  if (work__initialized) {
#ifdef AUTOWARE_QP_INTERFACE_OSQP_1
    updateSetting(work_.get(), &OSQPSettings::verbose, is_verbose);
#else
    osqp_update_verbose(work_.get(), is_verbose);  // for current work
#endif
  }
}

void OSQPInterface::updateRhoInterval(const int rho_interval)
{
  settings_->adaptive_rho_interval = rho_interval;  // for default setting
}

void OSQPInterface::updateRho(const double rho)
{
  settings_->rho = rho;
  if (work__initialized) {
    osqp_update_rho(work_.get(), rho);
  }
}

void OSQPInterface::updateAlpha(const double alpha)
{
  settings_->alpha = alpha;
  if (work__initialized) {
#ifdef AUTOWARE_QP_INTERFACE_OSQP_1
    updateSetting(work_.get(), &OSQPSettings::alpha, alpha);
#else
    osqp_update_alpha(work_.get(), alpha);
#endif
  }
}

void OSQPInterface::updateScaling(const int scaling)
{
  settings_->scaling = scaling;
}

void OSQPInterface::updatePolish(const bool polish)
{
#ifdef AUTOWARE_QP_INTERFACE_OSQP_1
  settings_->polishing = polish;
  if (work__initialized) {
    updateSetting(work_.get(), &OSQPSettings::polishing, polish);
  }
#else
  settings_->polish = polish;
  if (work__initialized) {
    osqp_update_polish(work_.get(), polish);
  }
#endif
}

void OSQPInterface::updatePolishRefinementIteration(const int polish_refine_iter)
{
  if (polish_refine_iter < 0) {
    std::cerr << "Polish refinement iterations must be positive" << std::endl;
    return;
  }

  settings_->polish_refine_iter = polish_refine_iter;
  if (work__initialized) {
#ifdef AUTOWARE_QP_INTERFACE_OSQP_1
    updateSetting(work_.get(), &OSQPSettings::polish_refine_iter, polish_refine_iter);
#else
    osqp_update_polish_refine_iter(work_.get(), polish_refine_iter);
#endif
  }
}

void OSQPInterface::updateCheckTermination(const int check_termination)
{
  if (check_termination < 0) {
    std::cerr << "Check termination must be positive" << std::endl;
    return;
  }

  settings_->check_termination = check_termination;
  if (work__initialized) {
#ifdef AUTOWARE_QP_INTERFACE_OSQP_1
    updateSetting(work_.get(), &OSQPSettings::check_termination, check_termination);
#else
    osqp_update_check_termination(work_.get(), check_termination);
#endif
  }
}

bool OSQPInterface::setWarmStart(
  const std::vector<double> & primal_variables, const std::vector<double> & dual_variables)
{
  return setPrimalVariables(primal_variables) && setDualVariables(dual_variables);
}

bool OSQPInterface::setPrimalVariables(const std::vector<double> & primal_variables)
{
  if (!work__initialized) {
    return false;
  }

#ifdef AUTOWARE_QP_INTERFACE_OSQP_1
  const auto result = osqp_warm_start(work_.get(), primal_variables.data(), OSQP_NULL);
#else
  const auto result = osqp_warm_start_x(work_.get(), primal_variables.data());
#endif
  if (result != 0) {
    std::cerr << "Failed to set primal variables for warm start" << std::endl;
    return false;
  }

  return true;
}

bool OSQPInterface::setDualVariables(const std::vector<double> & dual_variables)
{
  if (!work__initialized) {
    return false;
  }

#ifdef AUTOWARE_QP_INTERFACE_OSQP_1
  const auto result = osqp_warm_start(work_.get(), OSQP_NULL, dual_variables.data());
#else
  const auto result = osqp_warm_start_y(work_.get(), dual_variables.data());
#endif
  if (result != 0) {
    std::cerr << "Failed to set dual variables for warm start" << std::endl;
    return false;
  }

  return true;
}

void OSQPInterface::updateP(const Eigen::MatrixXd & P_new)
{
  /*
  // Transform 'P' into an 'upper trapezoidal matrix'
  Eigen::MatrixXd P_trap = P_new.triangularView<Eigen::Upper>();
  // Transform 'P' into a sparse matrix and extract data as dynamic arrays
  Eigen::SparseMatrix<double> P_sparse = P_trap.sparseView();
  double *P_val_ptr = P_sparse.valuePtr();
  // Convert dynamic 'int' arrays to 'c_int' arrays (OSQP input type)
  c_int P_elem_N = P_sparse.nonZeros();
  */
  CSC_Matrix P_csc = calCSCMatrixTrapezoidal(P_new);
#ifdef AUTOWARE_QP_INTERFACE_OSQP_1
  osqp_update_data_mat(
    work_.get(), P_csc.vals_.data(), OSQP_NULL, static_cast<c_int>(P_csc.vals_.size()), OSQP_NULL,
    OSQP_NULL, 0);
#else
  osqp_update_P(work_.get(), P_csc.vals_.data(), OSQP_NULL, static_cast<c_int>(P_csc.vals_.size()));
#endif
}

void OSQPInterface::updateCscP(const CSC_Matrix & P_csc)
{
#ifdef AUTOWARE_QP_INTERFACE_OSQP_1
  osqp_update_data_mat(
    work_.get(), P_csc.vals_.data(), OSQP_NULL, static_cast<c_int>(P_csc.vals_.size()), OSQP_NULL,
    OSQP_NULL, 0);
#else
  osqp_update_P(work_.get(), P_csc.vals_.data(), OSQP_NULL, static_cast<c_int>(P_csc.vals_.size()));
#endif
}

void OSQPInterface::updateA(const Eigen::MatrixXd & A_new)
{
  /*
  // Transform 'A' into a sparse matrix and extract data as dynamic arrays
  Eigen::SparseMatrix<double> A_sparse = A_new.sparseView();
  double *A_val_ptr = A_sparse.valuePtr();
  // Convert dynamic 'int' arrays to 'c_int' arrays (OSQP input type)
  c_int A_elem_N = A_sparse.nonZeros();
  */
  CSC_Matrix A_csc = calCSCMatrix(A_new);
#ifdef AUTOWARE_QP_INTERFACE_OSQP_1
  osqp_update_data_mat(
    work_.get(), OSQP_NULL, OSQP_NULL, 0, A_csc.vals_.data(), OSQP_NULL,
    static_cast<c_int>(A_csc.vals_.size()));
#else
  osqp_update_A(work_.get(), A_csc.vals_.data(), OSQP_NULL, static_cast<c_int>(A_csc.vals_.size()));
#endif
  return;
}

void OSQPInterface::updateCscA(const CSC_Matrix & A_csc)
{
#ifdef AUTOWARE_QP_INTERFACE_OSQP_1
  osqp_update_data_mat(
    work_.get(), OSQP_NULL, OSQP_NULL, 0, A_csc.vals_.data(), OSQP_NULL,
    static_cast<c_int>(A_csc.vals_.size()));
#else
  osqp_update_A(work_.get(), A_csc.vals_.data(), OSQP_NULL, static_cast<c_int>(A_csc.vals_.size()));
#endif
}

void OSQPInterface::updateQ(const std::vector<double> & q_new)
{
  // OSQP takes a const c_float* (== const double*), so the vector data can be
  // passed directly without copying into a temporary.
#ifdef AUTOWARE_QP_INTERFACE_OSQP_1
  osqp_update_data_vec(work_.get(), q_new.data(), OSQP_NULL, OSQP_NULL);
#else
  osqp_update_lin_cost(work_.get(), q_new.data());
#endif
}

void OSQPInterface::updateL(const std::vector<double> & l_new)
{
#ifdef AUTOWARE_QP_INTERFACE_OSQP_1
  osqp_update_data_vec(work_.get(), OSQP_NULL, l_new.data(), OSQP_NULL);
#else
  osqp_update_lower_bound(work_.get(), l_new.data());
#endif
}

void OSQPInterface::updateU(const std::vector<double> & u_new)
{
#ifdef AUTOWARE_QP_INTERFACE_OSQP_1
  osqp_update_data_vec(work_.get(), OSQP_NULL, OSQP_NULL, u_new.data());
#else
  osqp_update_upper_bound(work_.get(), u_new.data());
#endif
}

void OSQPInterface::updateBounds(
  const std::vector<double> & l_new, const std::vector<double> & u_new)
{
#ifdef AUTOWARE_QP_INTERFACE_OSQP_1
  osqp_update_data_vec(work_.get(), OSQP_NULL, l_new.data(), u_new.data());
#else
  osqp_update_bounds(work_.get(), l_new.data(), u_new.data());
#endif
}

int OSQPInterface::getIterationNumber() const
{
  return static_cast<int>(work_->info->iter);
}

std::string OSQPInterface::getStatus() const
{
  return status_to_string(latest_work_info_.status_val);
}

bool OSQPInterface::isSolved() const
{
  return latest_work_info_.status_val == 1;
}

int OSQPInterface::getPolishStatus() const
{
  return static_cast<int>(latest_work_info_.status_polish);
}

std::vector<double> OSQPInterface::getDualSolution() const
{
  double * sol_y = work_->solution->y;
#ifdef AUTOWARE_QP_INTERFACE_OSQP_1
  OSQPInt m = 0;
  OSQPInt n = 0;
  osqp_get_dimensions(work_.get(), &m, &n);
#else
  const c_int m = data_->m;
#endif
  std::vector<double> dual_solution(sol_y, sol_y + m);
  return dual_solution;
}

std::vector<double> OSQPInterface::optimizeImpl()
{
  osqp_solve(work_.get());

  double * sol_x = work_->solution->x;
  std::vector<double> sol_primal(sol_x, sol_x + param_n_);

  latest_work_info_ = *(work_->info);

  if (!enable_warm_start_) {
    work_.reset();
    work__initialized = false;
  }

  return sol_primal;
}

std::vector<double> OSQPInterface::optimize(
  CSC_Matrix P, CSC_Matrix A, const std::vector<double> & q, const std::vector<double> & l,
  const std::vector<double> & u)
{
  initializeCSCProblemImpl(P, A, q, l, u);
  const auto result = optimizeImpl();

  // show polish status if not successful
  const int status_polish = static_cast<int>(latest_work_info_.status_polish);
  // OSQP 1.x: 2 means that polishing found no active set and skipped, which is not an error.
  if (status_polish != 1 && status_polish != 2) {
    const auto msg = status_polish == 0    ? "unperformed"
                     : status_polish == -1 ? "unsuccessful"
                                           : "unknown";
    std::cerr << "osqp polish process failed : " << msg << ". The result may be inaccurate"
              << std::endl;
  }

  return result;
}

}  // namespace autoware::qp_interface
