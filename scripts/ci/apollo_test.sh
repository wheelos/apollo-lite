#! /usr/bin/env bash

###############################################################################
# Copyright 2020 The Apollo Authors. All Rights Reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
###############################################################################

set -e

TOP_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd -P)"
# Bazel tests use their own runfiles, not a previously built runtime's libraries.
APOLLO_BUILD_PHASE=1 source "${TOP_DIR}/scripts/apollo_base.sh"
source "${TOP_DIR}/scripts/cyber_targets.sh"
source "${TOP_DIR}/scripts/module_targets.sh"

ARCH="$(uname -m)"

USE_GPU=-1

CMDLINE_OPTIONS=()
SHORTHAND_TARGETS=
DISABLED_TARGETS=

function _determine_drivers_disabled() {
  :
}

function _determine_perception_disabled() {
  if [ "${USE_GPU}" -eq 0 ]; then
    warning "Perception can't work without GPU, targets under 'modules/perception' skipped"
    DISABLED_TARGETS="${DISABLED_TARGETS} except @wheelos_perception//modules/perception/..."
  fi
}

function _determine_planning_disabled() {
  if [ "${USE_GPU}" -eq 0 ]; then
    DISABLED_TARGETS="${DISABLED_TARGETS} except @wheelos_planning//modules/planning/open_space/trajectory_smoother:planning_block"
  fi
}

function _determine_map_disabled() {
  if [ "${USE_GPU}" -eq 0 ]; then
    DISABLED_TARGETS="${DISABLED_TARGETS} except @wheelos_planning//modules/map/pnc_map:cuda_pnc_util \
                      except @wheelos_planning//modules/map/pnc_map:cuda_util_test"
  fi
}

# bazel run @wheelos_planning//modules/planning/tools:inference_demo crash
function determine_disabled_targets() {
  if [[ "$#" -eq 0 ]]; then
    _determine_drivers_disabled
    _determine_perception_disabled
    _determine_planning_disabled
    _determine_map_disabled
    echo "${DISABLED_TARGETS}"
    return
  fi

  for component in $@; do
    case "${component}" in
      drivers)
        _determine_drivers_disabled
        ;;
      perception)
        _determine_perception_disabled
        ;;
      planning)
        _determine_planning_disabled
        ;;
      map)
        _determine_map_disabled
        ;;
    esac
  done

  echo "${DISABLED_TARGETS}"
}

function determine_test_targets() {
  local targets_all
  if [ "$#" -eq 0 ]; then
    targets_all="//modules/... union $(cyber_core_target)"
    targets_all+="$(capability_targets)"
    targets_all+=" union //tools/control/tests:motion_chain_contract_test"
    echo "${targets_all}"
    return
  fi

  for component in $@; do
    local test_targets
    if [ "${component}" = "hardware" ]; then
      test_targets="//tools/hardware:tests"
    elif [ "${component}" = "drivers" ]; then
      test_targets="@hardware.camera//... union @hardware.camera_gst//... union @hardware.image_decompress//... union @hardware.canbus//... union @hardware.lidar//... union @hardware.radar//... union @hardware.gnss//... union @hardware.hal//... union @hardware.audio//... union @hardware.video//..."
    elif [ "${component}" = "canbus" ]; then
      test_targets="@hardware.vehicle//..."
    elif [ "${component}" = "transform" ]; then
      test_targets="@wheelos_transform//modules/transform/..."
    elif [ "${component}" = "control" ]; then
      test_targets="@wheelos_control//... union //tools/control/tests:motion_chain_contract_test"
    elif test_targets="$(module_recursive_target "${component}")"; then
      :
    elif [ "${component}" = "cyber" ]; then
      test_targets="$(cyber_core_target)"
    elif [ -d "${APOLLO_ROOT_DIR}/modules/${component}" ]; then
      test_targets="//modules/${component}/..."
    else
      error "Directory <APOLLO_ROOT_DIR>/modules/${component} not found. Exiting ..."
      exit 1
    fi
    if [ -z "${targets_all}" ]; then
      targets_all="${test_targets}"
    else
      targets_all="${targets_all} union ${test_targets}"
    fi
  done
  echo "${targets_all}" | sed -e 's/^[[:space:]]*//'
}

function _chk_n_set_gpu_arg() {
  local arg="$1"
  local use_gpu=-1
  if [ "${arg}" = "cpu" ]; then
    use_gpu=0
  elif [ "${arg}" = "gpu" ]; then
    use_gpu=1
  else
    # Do nothing
    return 0
  fi

  if [[ "${USE_GPU}" -lt 0 || "${USE_GPU}" = "${use_gpu}" ]]; then
    USE_GPU="${use_gpu}"
    return 0
  fi

  error "Mixed use of '--config=cpu' and '--config=gpu' may" \
    "lead to unexpected behavior. Exiting..."
  exit 1
}

function parse_cmdline_arguments() {
  local -a known_options=()
  local remained_args=""

  for ((pos = 1; pos <= $#; pos++)); do #do echo "$#" "$i" "${!i}"; done
    local opt="${!pos}"
    local optarg

    case "${opt}" in
      --config=*)
        optarg="${opt#*=}"
        known_options+=("${opt}")
        _chk_n_set_gpu_arg "${optarg}"
        ;;
      --config|-c|--define|--platforms)
        ((++pos))
        optarg="${!pos}"
        if [[ -z "${optarg}" ]]; then
          error "Missing value for ${opt}"
          exit 2
        fi
        known_options+=("${opt}" "${optarg}")
        if [[ "${opt}" == "--config" ]]; then
          _chk_n_set_gpu_arg "${optarg}"
        fi
        ;;
      --*=*)
        known_options+=("${opt}")
        ;;
      --*)
        error "Use --option=value for Bazel options: ${opt}"
        exit 2
        ;;
      *)
        remained_args="${remained_args} ${opt}"
        ;;
    esac
  done
  # Strip leading whitespaces
  remained_args="$(echo "${remained_args}" | sed -e 's/^[[:space:]]*//')"

  CMDLINE_OPTIONS=("${known_options[@]}")
  if [[ -d "${TOP_DIR}/pkgs" && "${STAGE:-dev}" == "dev" && " ${CMDLINE_OPTIONS[*]} " != *" --config=dev "* ]]; then
    CMDLINE_OPTIONS=(--config=dev "${CMDLINE_OPTIONS[@]}")
  fi
  SHORTHAND_TARGETS="${remained_args}"
}

function determine_cpu_or_gpu_test() {
  if [ "${USE_GPU}" -lt 0 ]; then
    if [ "${USE_GPU_TARGET}" -eq 0 ]; then
      CMDLINE_OPTIONS=(--config=cpu "${CMDLINE_OPTIONS[@]}")
    else
      CMDLINE_OPTIONS=(--config=gpu "${CMDLINE_OPTIONS[@]}")
    fi
    # USE_GPU unset, defaults to USE_GPU_TARGET
    USE_GPU="${USE_GPU_TARGET}"
  elif [ "${USE_GPU}" -gt "${USE_GPU_TARGET}" ]; then
    warning "USE_GPU=${USE_GPU} without GPU can't compile. Exiting ..."
    exit 1
  fi

  if [ "${USE_GPU}" -eq 1 ]; then
    ok "UnitTest run under GPU mode on ${ARCH} platform."
  else
    ok "UnitTest run under CPU mode on ${ARCH} platform."
  fi
}

function format_bazel_targets() {
  local targets="$(echo $@ | xargs)"
  targets="${targets// union / }"   # replace all matches of "A union B" to "A B"
  targets="${targets// except / -}" # replaces all matches of "A except B" to "A-B"
  echo "${targets}"
}

function _bazel_cmd() {
  command -v bazelisk || command -v bazel
}

function run_bazel_test() {
  local bazel_cmd
  bazel_cmd="$(_bazel_cmd)"

  local test_targets
  test_targets="$(determine_test_targets ${SHORTHAND_TARGETS})"

  local disabled_targets
  disabled_targets="$(determine_disabled_targets ${SHORTHAND_TARGETS})"
  disabled_targets="$(echo ${disabled_targets} | xargs)"

  # Note(storypku): Workaround for "/usr/bin/bazel: Argument list too long"
  # bazel test ${CMDLINE_OPTIONS} ${job_args} $(bazel query ${test_targets} ${disabled_targets})
  local formatted_targets="$(format_bazel_targets ${test_targets} ${disabled_targets})"

  info "Test Overview: "
  info "${TAB}USE_GPU: ${USE_GPU}  [ 0 for CPU, 1 for GPU ]"
  info "${TAB}Test Options: ${GREEN}${CMDLINE_OPTIONS[*]}${NO_COLOR}"
  info "${TAB}Test Targets: ${GREEN}${test_targets}${NO_COLOR}"
  info "${TAB}Disabled:     ${YELLOW}${disabled_targets}${NO_COLOR}"

  local -a job_args=("--jobs=$(nproc)" "--local_resources=memory=HOST_RAM*0.7")
  local -a target_args=()
  read -r -a target_args <<< "${formatted_targets}"
  "${bazel_cmd}" test "${job_args[@]}" "${CMDLINE_OPTIONS[@]}" -- "${target_args[@]}"
}

function main() {
  if ! "${APOLLO_IN_DOCKER}"; then
    error "This test operation must be run from within docker container"
    exit 1
  fi

  parse_cmdline_arguments "$@"
  determine_cpu_or_gpu_test

  run_bazel_test
  success "Done testing ${SHORTHAND_TARGETS:-Apollo}. Enjoy"
}

main "$@"
