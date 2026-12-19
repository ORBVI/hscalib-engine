# SPDX-License-Identifier: MPL-2.0
# Renders synthetic datasets (four cameras, and three cameras with camera 1 as the reference),
# runs TSCM_Calib on them and checks the results against the ground truth.
# Invoked by CTest with -DSYNTH= -DCLI= -DWORK=.
file(REMOVE_RECURSE "${WORK}")

function(calibrate name cameras frames seed camera_list pair_list reference)
  execute_process(COMMAND "${SYNTH}" render --out "${WORK}/${name}" --cameras ${cameras}
                          --frames ${frames} --seed ${seed}
                  RESULT_VARIABLE status)
  if(NOT status EQUAL 0)
    message(FATAL_ERROR "${name}: rendering failed: ${status}")
  endif()
  execute_process(COMMAND "${CLI}" --dataset "${WORK}/${name}" --cameras ${camera_list}
                          --pairs ${pair_list} --reference ${reference} --headless
                  RESULT_VARIABLE status OUTPUT_VARIABLE out ERROR_VARIABLE err)
  message("${out}")
  if(NOT status EQUAL 0)
    message(FATAL_ERROR "${name}: TSCM_Calib exit ${status}: ${err}")
  endif()
  foreach(file tscm_physical.yaml tscm_report.json)
    if(NOT EXISTS "${WORK}/${name}/results/${file}")
      message(FATAL_ERROR "${name}: missing default output results/${file}")
    endif()
  endforeach()
  if(NOT out MATCHES "Calibration complete: ")
    message(FATAL_ERROR "${name}: missing completion line")
  endif()
  file(READ "${WORK}/${name}/results/tscm_report.json" report)
  message("${report}")
  if(NOT report MATCHES "\"reference_camera\": \"${reference}\"")
    message(FATAL_ERROR "${name}: report does not name the reference camera ${reference}")
  endif()
  execute_process(COMMAND "${SYNTH}" verify --truth "${WORK}/${name}/truth.yaml"
                          --result "${WORK}/${name}/results/tscm_physical.yaml"
                          --max-model-px 0.5 --max-rotation-deg 0.1 --max-translation-mm 1.0
                  RESULT_VARIABLE status OUTPUT_VARIABLE out)
  message("${out}")
  if(NOT status EQUAL 0)
    message(FATAL_ERROR "${name}: calibration differs from the ground truth")
  endif()
endfunction()

calibrate(four 4 60 3 "cam0,cam1,cam2,cam3" "cam0:cam1,cam1:cam2,cam2:cam3,cam3:cam0" cam0)
calibrate(three 3 45 5 "cam0,cam1,cam2" "cam1:cam2,cam0:cam1,cam2:cam0" cam1)

# Exit codes of the command line contract.
execute_process(COMMAND "${CLI}" RESULT_VARIABLE status OUTPUT_QUIET ERROR_QUIET)
if(NOT status EQUAL 2)
  message(FATAL_ERROR "missing --dataset must exit 2, got ${status}")
endif()
execute_process(COMMAND "${CLI}" --dataset "${WORK}/four" RESULT_VARIABLE status OUTPUT_QUIET ERROR_QUIET)
if(NOT status EQUAL 2)
  message(FATAL_ERROR "missing --cameras must exit 2, got ${status}")
endif()
execute_process(COMMAND "${CLI}" --dataset "${WORK}/four" --cameras cam0,cam1 --pairs cam0:cam0
                RESULT_VARIABLE status OUTPUT_QUIET ERROR_QUIET)
if(NOT status EQUAL 2)
  message(FATAL_ERROR "a camera paired with itself must exit 2, got ${status}")
endif()
execute_process(COMMAND "${CLI}" --help RESULT_VARIABLE status OUTPUT_QUIET ERROR_QUIET)
if(NOT status EQUAL 0)
  message(FATAL_ERROR "--help must exit 0, got ${status}")
endif()
execute_process(COMMAND "${CLI}" --dataset "${WORK}/missing" --cameras a,b --pairs a:b
                RESULT_VARIABLE status OUTPUT_QUIET ERROR_QUIET)
if(NOT status EQUAL 9)
  message(FATAL_ERROR "missing dataset must exit 9, got ${status}")
endif()
