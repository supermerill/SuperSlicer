# Inspect only the host's import block: C++ runtime imports are not host calls.
execute_process(COMMAND "${LINKER}" /dump "/imports:${HOST}" "${PROBE}"
    RESULT_VARIABLE status OUTPUT_VARIABLE imports ERROR_VARIABLE error)
if(NOT status EQUAL 0)
    message(FATAL_ERROR "Cannot inspect the G-code facade probe: ${error}")
endif()
foreach(symbol IN ITEMS orchestrator_read_gcode orchestrator_encode_gcode_thumbnail
        orchestrator_gcode_thumbnail_supports_images)
    if(NOT imports MATCHES "[ \t]${symbol}[\r\n]")
        message(FATAL_ERROR "Missing C host import '${symbol}':\n${imports}")
    endif()
endforeach()
if(imports MATCHES "[ \t][?]")
    message(FATAL_ERROR "The G-code facade probe imports a C++ host symbol:\n${imports}")
endif()
