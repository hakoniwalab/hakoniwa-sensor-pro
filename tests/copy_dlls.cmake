# Copies DLLs beside a test program on Windows: cmake -DDLLS=<a*b*...> -DDEST=<dir> -P copy_dlls.cmake
# "*" separates the files (it cannot be in a Windows path, and cmd.exe leaves it alone).
# Programs link in parallel and share one directory, so the copies take turns under a lock.
file(LOCK "${DEST}/.copy_dlls.lock" GUARD PROCESS TIMEOUT 300)
string(REPLACE "*" ";" _dlls "${DLLS}")
foreach(_dll IN LISTS _dlls)
    if(_dll)
        execute_process(COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${_dll}" "${DEST}" RESULT_VARIABLE _result)
        if(NOT _result EQUAL 0)
            message(FATAL_ERROR "cannot copy ${_dll} to ${DEST}")
        endif()
    endif()
endforeach()
