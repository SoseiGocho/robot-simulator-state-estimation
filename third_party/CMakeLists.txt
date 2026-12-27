# eigen
add_subdirectory(eigen)

# nlohmann/json (header-only JSON parser for experiment configuration files)
set(JSON_BuildTests OFF CACHE INTERNAL "")
set(JSON_SystemInclude ON CACHE INTERNAL "")
add_subdirectory(nlohmann_json)

# GoogleTest (unit testing framework) — only when tests are built.
if(BUILD_TESTING)
    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
    add_subdirectory(googletest)
endif()

