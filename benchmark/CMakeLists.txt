# Benchmark app

set(RBOX3D_BENCHMARK_FILES
	main.c
)

add_executable(benchmark ${RBOX3D_BENCHMARK_FILES})

set_target_properties(benchmark PROPERTIES
	C_STANDARD 17
	C_STANDARD_REQUIRED YES
	C_EXTENSIONS NO
)

if (RBOX3D_COMPILE_WARNING_AS_ERROR)
	set_target_properties(benchmark PROPERTIES COMPILE_WARNING_AS_ERROR ON)
endif()

target_link_libraries(benchmark PRIVATE rebox3d shared)

source_group(TREE ${CMAKE_CURRENT_SOURCE_DIR} PREFIX "" FILES ${RBOX3D_BENCHMARK_FILES})