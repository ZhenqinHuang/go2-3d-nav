if(NOT DEFINED PROBE OR NOT DEFINED INVALID_FLAG OR NOT DEFINED INVALID_VALUE)
  message(FATAL_ERROR "CLI rejection test arguments are incomplete")
endif()

execute_process(
  COMMAND "${PROBE}" --source ignored.pcd --target ignored.pcd
          "${INVALID_FLAG}" "${INVALID_VALUE}"
  RESULT_VARIABLE PROBE_RESULT
  OUTPUT_VARIABLE PROBE_STDOUT
  ERROR_VARIABLE PROBE_STDERR)

if(NOT PROBE_RESULT EQUAL 2)
  message(FATAL_ERROR
    "Expected CLI parse exit 2, got ${PROBE_RESULT}; stdout=${PROBE_STDOUT}; stderr=${PROBE_STDERR}")
endif()
if(NOT PROBE_STDERR MATCHES "requires a finite numeric value")
  message(FATAL_ERROR "CLI parse rejection was not explicit: ${PROBE_STDERR}")
endif()
