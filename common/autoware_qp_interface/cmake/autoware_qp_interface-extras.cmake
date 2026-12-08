# Copyright 2026 The Autoware Contributors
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

# proxsuite links cereal::cereal, and libcereal-dev 1.3.1 on Ubuntu 22.04 exports "/include" as its include directory.
# This file also runs in each package that links autoware_qp_interface::autoware_qp_interface.
# TODO: remove this when proxsuite handles it or Humble support ends: https://github.com/Simple-Robotics/proxsuite/issues/503
if(TARGET cereal::cereal)
  get_target_property(_cereal_include_dirs cereal::cereal INTERFACE_INCLUDE_DIRECTORIES)
  if(_cereal_include_dirs STREQUAL "/include")
    set_target_properties(cereal::cereal PROPERTIES INTERFACE_INCLUDE_DIRECTORIES "/usr/include")
  endif()
endif()
