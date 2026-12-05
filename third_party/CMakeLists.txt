# eigen
add_subdirectory(eigen)

# nlohmann/json (header-only JSON parser for experiment configuration files)
set(JSON_BuildTests OFF CACHE INTERNAL "")
set(JSON_SystemInclude ON CACHE INTERNAL "")
add_subdirectory(nlohmann_json)

