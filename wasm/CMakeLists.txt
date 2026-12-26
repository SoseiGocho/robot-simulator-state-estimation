if(EMSCRIPTEN)
    add_executable(binding binding.cpp)
    target_link_libraries(binding PRIVATE robot_simulator_state_estimation_lib)
    target_link_options(binding PRIVATE
        -lembind
        -sALLOW_MEMORY_GROWTH=1 -sMODULARIZE=1 -sEXPORT_NAME=createModule
        -sDISABLE_EXCEPTION_CATCHING=0 -sEXCEPTION_STACK_TRACES=1)
    # Harness expects build/wasm/binding.js, not build/wasm/wasm/binding.js.
    set_target_properties(binding PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})
endif()
