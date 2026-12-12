# Copyright 2026 The Autoware Foundation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Add a closed-loop planning scenario test.
#
# The planners named by POLICY (a Python ``module:factory`` returning a
# ``autoware_testing.planning.carla_scenario.PlanningScenarioDriver``) drive the
# ego of SCENARIO in the scenario framework's own runner (autoware_carla_scenario,
# simulator backend from the scenario config), inside the pipx-managed scenario
# environment. The test is skipped when that environment is not installed, and
# fails when it is required (AUTOWARE_PLANNING_SCENARIO_REQUIRED=1) but missing.
#
# add_planning_scenario_test(<name>
#   POLICY <module:factory>
#   SCENARIO <scenario config, e.g. planning/stop_sign>
#   [MAP <map config, e.g. eval_nishishinjuku>]
#   [PYTHONPATH <dir> ...]         where POLICY's module is (default: test/planning_scenario)
#   [ARGS <hydra override> ...]    further overrides
#   [ENV <KEY=VALUE> ...]          environment of the scenario run
#   [TIMEOUT <seconds>])           default 600
#
# The run's output (result JSON, per-tick planner record, log, summary.json) is
# in ${CMAKE_BINARY_DIR}/planning_scenario/<name>.
function(add_planning_scenario_test name)
  cmake_parse_arguments(PARSE_ARGV 1 pst "" "POLICY;SCENARIO;MAP;TIMEOUT" "PYTHONPATH;ARGS;ENV")
  if(NOT pst_POLICY OR NOT pst_SCENARIO)
    message(FATAL_ERROR "add_planning_scenario_test(${name}): POLICY and SCENARIO are required")
  endif()
  if(NOT pst_TIMEOUT)
    set(pst_TIMEOUT 600)
  endif()
  if(NOT pst_PYTHONPATH)
    set(pst_PYTHONPATH "${CMAKE_CURRENT_SOURCE_DIR}/test/planning_scenario")
  endif()

  set(output_dir "${CMAKE_BINARY_DIR}/planning_scenario/${name}")
  set(result_file "${AMENT_TEST_RESULTS_DIR}/${PROJECT_NAME}/${name}.xunit.xml")
  set(cmd "${Python3_EXECUTABLE}" -m autoware_testing.planning.scenario_test
    --name "${name}" --policy "${pst_POLICY}"
    --output-dir "${output_dir}" --junit "${result_file}"
    --timeout "${pst_TIMEOUT}")
  foreach(dir IN LISTS pst_PYTHONPATH)
    list(APPEND cmd --pythonpath "${dir}")
  endforeach()
  foreach(item IN LISTS pst_ENV)
    list(APPEND cmd --env "${item}")
  endforeach()
  list(APPEND cmd -- "scenario=${pst_SCENARIO}")
  if(pst_MAP)
    list(APPEND cmd "map=${pst_MAP}")
  endif()
  list(APPEND cmd ${pst_ARGS})

  # ament's run_test.py adds 60 s to its own kill timeout; the runner stops the scenario first.
  math(EXPR ctest_timeout "${pst_TIMEOUT} + 60")
  ament_add_test(${name}
    COMMAND ${cmd}
    RESULT_FILE "${result_file}"
    TIMEOUT ${ctest_timeout}
  )
  set_tests_properties(${name} PROPERTIES LABELS "planning_scenario")
endfunction()
