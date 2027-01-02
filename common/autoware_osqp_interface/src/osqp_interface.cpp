// Copyright 2021 The Autoware Foundation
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

#include "autoware/osqp_interface/osqp_interface.hpp"

#include "autoware/osqp_interface/csc_matrix_conv.hpp"
#include "osqp/osqp.h"

#include <chrono>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <tuple>
#include <vector>

namespace
{
#ifdef AUTOWARE_OSQP_INTERFACE_OSQP_1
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

namespace autoware::osqp_interface
{
OSQPInterface::OSQPInterface(const c_float eps_abs, const bool polish)
: m_work{nullptr, OSQPWorkspaceDeleter}
{
  m_settings = std::make_unique<OSQPSettings>();
#ifndef AUTOWARE_OSQP_INTERFACE_OSQP_1
  m_data = std::make_unique<OSQPData>();
#endif

  if (m_settings) {
    osqp_set_default_settings(m_settings.get());
    m_settings->alpha = 1.6;  // Change alpha parameter
    m_settings->eps_rel = 1.0E-4;
    m_settings->eps_abs = eps_abs;
    m_settings->eps_prim_inf = 1.0E-4;
    m_settings->eps_dual_inf = 1.0E-4;
    m_settings->max_iter = 4000;
    m_settings->verbose = false;
#ifdef AUTOWARE_OSQP_INTERFACE_OSQP_1
    m_settings->warm_starting = true;
    m_settings->polishing = polish;
#else
    m_settings->warm_start = true;
    m_settings->polish = polish;
#endif
  }
  m_exitflag = 0;
}

OSQPInterface::OSQPInterface(
  const Eigen::MatrixXd & P, const Eigen::MatrixXd & A, const std::vector<double> & q,
  const std::vector<double> & l, const std::vector<double> & u, const c_float eps_abs)
: OSQPInterface(eps_abs)
{
  initializeProblem(P, A, q, l, u);
}

OSQPInterface::OSQPInterface(
  const CSC_Matrix & P, const CSC_Matrix & A, const std::vector<double> & q,
  const std::vector<double> & l, const std::vector<double> & u, const c_float eps_abs)
: OSQPInterface(eps_abs)
{
  initializeProblem(P, A, q, l, u);
}

OSQPInterface::~OSQPInterface()
{
#ifndef AUTOWARE_OSQP_INTERFACE_OSQP_1
  if (m_data->P) free(m_data->P);
  if (m_data->A) free(m_data->A);
#endif
}

void OSQPInterface::OSQPWorkspaceDeleter(Workspace * ptr) noexcept
{
  if (ptr != nullptr) {
    osqp_cleanup(ptr);
  }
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
#ifdef AUTOWARE_OSQP_INTERFACE_OSQP_1
  osqp_update_data_mat(
    m_work.get(), P_csc.m_vals.data(), OSQP_NULL, static_cast<c_int>(P_csc.m_vals.size()),
    OSQP_NULL, OSQP_NULL, 0);
#else
  osqp_update_P(
    m_work.get(), P_csc.m_vals.data(), OSQP_NULL, static_cast<c_int>(P_csc.m_vals.size()));
#endif
}

void OSQPInterface::updateCscP(const CSC_Matrix & P_csc)
{
#ifdef AUTOWARE_OSQP_INTERFACE_OSQP_1
  osqp_update_data_mat(
    m_work.get(), P_csc.m_vals.data(), OSQP_NULL, static_cast<c_int>(P_csc.m_vals.size()),
    OSQP_NULL, OSQP_NULL, 0);
#else
  osqp_update_P(
    m_work.get(), P_csc.m_vals.data(), OSQP_NULL, static_cast<c_int>(P_csc.m_vals.size()));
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
#ifdef AUTOWARE_OSQP_INTERFACE_OSQP_1
  osqp_update_data_mat(
    m_work.get(), OSQP_NULL, OSQP_NULL, 0, A_csc.m_vals.data(), OSQP_NULL,
    static_cast<c_int>(A_csc.m_vals.size()));
#else
  osqp_update_A(
    m_work.get(), A_csc.m_vals.data(), OSQP_NULL, static_cast<c_int>(A_csc.m_vals.size()));
#endif
  return;
}

void OSQPInterface::updateCscA(const CSC_Matrix & A_csc)
{
#ifdef AUTOWARE_OSQP_INTERFACE_OSQP_1
  osqp_update_data_mat(
    m_work.get(), OSQP_NULL, OSQP_NULL, 0, A_csc.m_vals.data(), OSQP_NULL,
    static_cast<c_int>(A_csc.m_vals.size()));
#else
  osqp_update_A(
    m_work.get(), A_csc.m_vals.data(), OSQP_NULL, static_cast<c_int>(A_csc.m_vals.size()));
#endif
}

void OSQPInterface::updateQ(const std::vector<double> & q_new)
{
  std::vector<double> q_tmp(q_new.begin(), q_new.end());
  double * q_dyn = q_tmp.data();
#ifdef AUTOWARE_OSQP_INTERFACE_OSQP_1
  osqp_update_data_vec(m_work.get(), q_dyn, OSQP_NULL, OSQP_NULL);
#else
  osqp_update_lin_cost(m_work.get(), q_dyn);
#endif
}

void OSQPInterface::updateL(const std::vector<double> & l_new)
{
  std::vector<double> l_tmp(l_new.begin(), l_new.end());
  double * l_dyn = l_tmp.data();
#ifdef AUTOWARE_OSQP_INTERFACE_OSQP_1
  osqp_update_data_vec(m_work.get(), OSQP_NULL, l_dyn, OSQP_NULL);
#else
  osqp_update_lower_bound(m_work.get(), l_dyn);
#endif
}

void OSQPInterface::updateU(const std::vector<double> & u_new)
{
  std::vector<double> u_tmp(u_new.begin(), u_new.end());
  double * u_dyn = u_tmp.data();
#ifdef AUTOWARE_OSQP_INTERFACE_OSQP_1
  osqp_update_data_vec(m_work.get(), OSQP_NULL, OSQP_NULL, u_dyn);
#else
  osqp_update_upper_bound(m_work.get(), u_dyn);
#endif
}

void OSQPInterface::updateBounds(
  const std::vector<double> & l_new, const std::vector<double> & u_new)
{
  std::vector<double> l_tmp(l_new.begin(), l_new.end());
  std::vector<double> u_tmp(u_new.begin(), u_new.end());
  double * l_dyn = l_tmp.data();
  double * u_dyn = u_tmp.data();
#ifdef AUTOWARE_OSQP_INTERFACE_OSQP_1
  osqp_update_data_vec(m_work.get(), OSQP_NULL, l_dyn, u_dyn);
#else
  osqp_update_bounds(m_work.get(), l_dyn, u_dyn);
#endif
}

void OSQPInterface::updateEpsAbs(const double eps_abs)
{
  m_settings->eps_abs = eps_abs;  // for default setting
  if (m_work_initialized) {
#ifdef AUTOWARE_OSQP_INTERFACE_OSQP_1
    updateSetting(m_work.get(), &OSQPSettings::eps_abs, eps_abs);
#else
    osqp_update_eps_abs(m_work.get(), eps_abs);  // for current work
#endif
  }
}

void OSQPInterface::updateEpsRel(const double eps_rel)
{
  m_settings->eps_rel = eps_rel;  // for default setting
  if (m_work_initialized) {
#ifdef AUTOWARE_OSQP_INTERFACE_OSQP_1
    updateSetting(m_work.get(), &OSQPSettings::eps_rel, eps_rel);
#else
    osqp_update_eps_rel(m_work.get(), eps_rel);  // for current work
#endif
  }
}

void OSQPInterface::updateMaxIter(const int max_iter)
{
  m_settings->max_iter = max_iter;  // for default setting
  if (m_work_initialized) {
#ifdef AUTOWARE_OSQP_INTERFACE_OSQP_1
    updateSetting(m_work.get(), &OSQPSettings::max_iter, max_iter);
#else
    osqp_update_max_iter(m_work.get(), max_iter);  // for current work
#endif
  }
}

void OSQPInterface::updateVerbose(const bool is_verbose)
{
  m_settings->verbose = is_verbose;  // for default setting
  if (m_work_initialized) {
#ifdef AUTOWARE_OSQP_INTERFACE_OSQP_1
    updateSetting(m_work.get(), &OSQPSettings::verbose, is_verbose);
#else
    osqp_update_verbose(m_work.get(), is_verbose);  // for current work
#endif
  }
}

void OSQPInterface::updateRhoInterval(const int rho_interval)
{
  m_settings->adaptive_rho_interval = rho_interval;  // for default setting
}

void OSQPInterface::updateRho(const double rho)
{
  m_settings->rho = rho;
  if (m_work_initialized) {
    osqp_update_rho(m_work.get(), rho);
  }
}

void OSQPInterface::updateAlpha(const double alpha)
{
  m_settings->alpha = alpha;
  if (m_work_initialized) {
#ifdef AUTOWARE_OSQP_INTERFACE_OSQP_1
    updateSetting(m_work.get(), &OSQPSettings::alpha, alpha);
#else
    osqp_update_alpha(m_work.get(), alpha);
#endif
  }
}

void OSQPInterface::updateScaling(const int scaling)
{
  m_settings->scaling = scaling;
}

void OSQPInterface::updatePolish(const bool polish)
{
#ifdef AUTOWARE_OSQP_INTERFACE_OSQP_1
  m_settings->polishing = polish;
  if (m_work_initialized) {
    updateSetting(m_work.get(), &OSQPSettings::polishing, polish);
  }
#else
  m_settings->polish = polish;
  if (m_work_initialized) {
    osqp_update_polish(m_work.get(), polish);
  }
#endif
}

void OSQPInterface::updatePolishRefinementIteration(const int polish_refine_iter)
{
  if (polish_refine_iter < 0) {
    std::cerr << "Polish refinement iterations must be positive" << std::endl;
    return;
  }

  m_settings->polish_refine_iter = polish_refine_iter;
  if (m_work_initialized) {
#ifdef AUTOWARE_OSQP_INTERFACE_OSQP_1
    updateSetting(m_work.get(), &OSQPSettings::polish_refine_iter, polish_refine_iter);
#else
    osqp_update_polish_refine_iter(m_work.get(), polish_refine_iter);
#endif
  }
}

void OSQPInterface::updateCheckTermination(const int check_termination)
{
  if (check_termination < 0) {
    std::cerr << "Check termination must be positive" << std::endl;
    return;
  }

  m_settings->check_termination = check_termination;
  if (m_work_initialized) {
#ifdef AUTOWARE_OSQP_INTERFACE_OSQP_1
    updateSetting(m_work.get(), &OSQPSettings::check_termination, check_termination);
#else
    osqp_update_check_termination(m_work.get(), check_termination);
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
  if (!m_work_initialized) {
    return false;
  }

#ifdef AUTOWARE_OSQP_INTERFACE_OSQP_1
  const auto result = osqp_warm_start(m_work.get(), primal_variables.data(), OSQP_NULL);
#else
  const auto result = osqp_warm_start_x(m_work.get(), primal_variables.data());
#endif
  if (result != 0) {
    std::cerr << "Failed to set primal variables for warm start" << std::endl;
    return false;
  }

  return true;
}

bool OSQPInterface::setDualVariables(const std::vector<double> & dual_variables)
{
  if (!m_work_initialized) {
    return false;
  }

#ifdef AUTOWARE_OSQP_INTERFACE_OSQP_1
  const auto result = osqp_warm_start(m_work.get(), OSQP_NULL, dual_variables.data());
#else
  const auto result = osqp_warm_start_y(m_work.get(), dual_variables.data());
#endif
  if (result != 0) {
    std::cerr << "Failed to set dual variables for warm start" << std::endl;
    return false;
  }

  return true;
}

int64_t OSQPInterface::initializeProblem(
  const Eigen::MatrixXd & P, const Eigen::MatrixXd & A, const std::vector<double> & q,
  const std::vector<double> & l, const std::vector<double> & u)
{
  // check if arguments are valid
  std::stringstream ss;
  if (P.rows() != P.cols()) {
    ss << "P.rows() and P.cols() are not the same. P.rows() = " << P.rows()
       << ", P.cols() = " << P.cols();
    throw std::invalid_argument(ss.str());
  }
  if (P.rows() != static_cast<int>(q.size())) {
    ss << "P.rows() and q.size() are not the same. P.rows() = " << P.rows()
       << ", q.size() = " << q.size();
    throw std::invalid_argument(ss.str());
  }
  if (P.rows() != A.cols()) {
    ss << "P.rows() and A.cols() are not the same. P.rows() = " << P.rows()
       << ", A.cols() = " << A.cols();
    throw std::invalid_argument(ss.str());
  }
  if (A.rows() != static_cast<int>(l.size())) {
    ss << "A.rows() and l.size() are not the same. A.rows() = " << A.rows()
       << ", l.size() = " << l.size();
    throw std::invalid_argument(ss.str());
  }
  if (A.rows() != static_cast<int>(u.size())) {
    ss << "A.rows() and u.size() are not the same. A.rows() = " << A.rows()
       << ", u.size() = " << u.size();
    throw std::invalid_argument(ss.str());
  }

  CSC_Matrix P_csc = calCSCMatrixTrapezoidal(P);
  CSC_Matrix A_csc = calCSCMatrix(A);
  return initializeProblem(P_csc, A_csc, q, l, u);
}

int64_t OSQPInterface::initializeProblem(
  CSC_Matrix P_csc, CSC_Matrix A_csc, const std::vector<double> & q, const std::vector<double> & l,
  const std::vector<double> & u)
{
  m_param_n = static_cast<int>(q.size());

#ifdef AUTOWARE_OSQP_INTERFACE_OSQP_1
  const auto m = static_cast<OSQPInt>(l.size());
  OSQPCscMatrix P;
  OSQPCscMatrix_set_data(
    &P, m_param_n, m_param_n, static_cast<OSQPInt>(P_csc.m_vals.size()), P_csc.m_vals.data(),
    P_csc.m_row_idxs.data(), P_csc.m_col_idxs.data());
  OSQPCscMatrix A;
  OSQPCscMatrix_set_data(
    &A, m, m_param_n, static_cast<OSQPInt>(A_csc.m_vals.size()), A_csc.m_vals.data(),
    A_csc.m_row_idxs.data(), A_csc.m_col_idxs.data());

  OSQPSolver * solver = nullptr;
  m_exitflag =
    osqp_setup(&solver, &P, q.data(), &A, l.data(), u.data(), m, m_param_n, m_settings.get());
  m_work.reset(solver);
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
  m_data->m = static_cast<int>(l.size());

  /*****************
   * POPULATE DATA
   *****************/
  m_data->n = m_param_n;
  if (m_data->P) free(m_data->P);
  m_data->P = csc_matrix(
    m_data->n, m_data->n, static_cast<c_int>(P_csc.m_vals.size()), P_csc.m_vals.data(),
    P_csc.m_row_idxs.data(), P_csc.m_col_idxs.data());
  m_data->q = q_dyn;
  if (m_data->A) free(m_data->A);
  m_data->A = csc_matrix(
    m_data->m, m_data->n, static_cast<c_int>(A_csc.m_vals.size()), A_csc.m_vals.data(),
    A_csc.m_row_idxs.data(), A_csc.m_col_idxs.data());
  m_data->l = l_dyn;
  m_data->u = u_dyn;

  // Setup workspace
  OSQPWorkspace * workspace;
  m_exitflag = osqp_setup(&workspace, m_data.get(), m_settings.get());
  m_work.reset(workspace);
#endif
  m_work_initialized = true;

  return m_exitflag;
}

OSQPResult OSQPInterface::solve()
{
  // Solve Problem
  int32_t exit_flag = static_cast<int32_t>(osqp_solve(m_work.get()));

  /********************
   * EXTRACT SOLUTION
   ********************/
  double * sol_x = m_work->solution->x;
  double * sol_y = m_work->solution->y;
  std::vector<double> sol_primal(sol_x, sol_x + m_param_n);
#ifdef AUTOWARE_OSQP_INTERFACE_OSQP_1
  OSQPInt m = 0;
  OSQPInt n = 0;
  osqp_get_dimensions(m_work.get(), &m, &n);
#else
  const c_int m = m_data->m;
#endif
  std::vector<double> sol_lagrange_multiplier(sol_y, sol_y + m);

  int64_t status_polish = m_work->info->status_polish;
  int64_t status_solution = m_work->info->status_val;
  int64_t status_iteration = m_work->info->iter;

  // Result tuple
  OSQPResult result;

  result.primal_solution = sol_primal;
  result.lagrange_multipliers = sol_lagrange_multiplier;
  result.polish_status = static_cast<int>(status_polish);
  result.solution_status = static_cast<int>(status_solution);
  result.iteration_status = static_cast<int>(status_iteration);
  result.exit_flag = exit_flag;

  m_latest_work_info = *(m_work->info);

  return result;
}

OSQPResult OSQPInterface::optimize()
{
  // Run the solver on the stored problem representation.
  OSQPResult result = solve();
  return result;
}

OSQPResult OSQPInterface::optimize(
  const Eigen::MatrixXd & P, const Eigen::MatrixXd & A, const std::vector<double> & q,
  const std::vector<double> & l, const std::vector<double> & u)
{
  // Allocate memory for problem
  initializeProblem(P, A, q, l, u);

  // Run the solver on the stored problem representation.
  OSQPResult result = solve();

  m_work.reset();
  m_work_initialized = false;

  return result;
}

void OSQPInterface::logUnsolvedStatus(const std::string & prefix_message) const
{
  const int status = static_cast<int>(getStatus());
  if (status == 1) {
    // No need to log since optimization was solved.
    return;
  }

  // create message
  std::string output_message = "";
  if (prefix_message != "") {
    output_message = prefix_message + " ";
  }

  const auto status_message = getStatusMessage();
  output_message += "Optimization failed due to " + status_message;

  // log with warning
  RCLCPP_WARN(rclcpp::get_logger("osqp_interface"), "%s", output_message.c_str());
}
}  // namespace autoware::osqp_interface
