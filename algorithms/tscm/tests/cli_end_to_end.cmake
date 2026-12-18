# SPDX-License-Identifier: MPL-2.0
# Renders a synthetic four-camera dataset, runs TSCM_Calib on it and checks the result
# against the ground truth. Invoked by CTest with -DSYNTH= -DCLI= -DWORK=.
file(REMOVE_RECURSE "${WORK}")
execute_process(COMMAND "${SYNTH}" render --out "${WORK}/dataset" --frames 60 --seed 3
                RESULT_VARIABLE status)
if(NOT status EQUAL 0)
  message(FATAL_ERROR "rendering failed: ${status}")
endif()

execute_process(COMMAND "${CLI}" --dataset "${WORK}/dataset" --headless
                RESULT_VARIABLE status OUTPUT_VARIABLE out ERROR_VARIABLE err)
message("${out}")
if(NOT status EQUAL 0)
  message(FATAL_ERROR "TSCM_Calib exit ${status}: ${err}")
endif()
foreach(file tscm_physical.yaml tscm_report.json)
  if(NOT EXISTS "${WORK}/dataset/results/${file}")
    message(FATAL_ERROR "missing default output results/${file}")
  endif()
endforeach()
if(NOT out MATCHES "Calibration complete: ")
  message(FATAL_ERROR "missing completion line")
endif()
file(READ "${WORK}/dataset/results/tscm_report.json" report)
message("${report}")

execute_process(COMMAND "${SYNTH}" verify --truth "${WORK}/dataset/truth.yaml"
                        --result "${WORK}/dataset/results/tscm_physical.yaml"
                        --max-model-px 0.5 --max-rotation-deg 0.1 --max-translation-mm 1.0
                RESULT_VARIABLE status OUTPUT_VARIABLE out)
message("${out}")
if(NOT status EQUAL 0)
  message(FATAL_ERROR "calibration differs from the ground truth")
endif()

# Exit codes of the command line contract.
execute_process(COMMAND "${CLI}" RESULT_VARIABLE status OUTPUT_QUIET ERROR_QUIET)
if(NOT status EQUAL 2)
  message(FATAL_ERROR "missing --dataset must exit 2, got ${status}")
endif()
execute_process(COMMAND "${CLI}" --help RESULT_VARIABLE status OUTPUT_QUIET ERROR_QUIET)
if(NOT status EQUAL 0)
  message(FATAL_ERROR "--help must exit 0, got ${status}")
endif()
execute_process(COMMAND "${CLI}" --dataset "${WORK}/missing" RESULT_VARIABLE status OUTPUT_QUIET ERROR_QUIET)
if(NOT status EQUAL 9)
  message(FATAL_ERROR "missing dataset must exit 9, got ${status}")
endif()
