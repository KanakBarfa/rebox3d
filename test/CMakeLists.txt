# ReBox3d unit test app

set(RBOX3D_TEST_FILES
    main.c
    causal_bar.c
    causal_bar.h
    causal_rod.c
    causal_rod.h
	test_allocator.c
    test_bitset.c
	test_body.c
	test_body_query.c
	test_broad_phase.c
    test_causal_bar.c
    test_causal_block.c
    test_causal_grid.c
    test_causal_prism.c
    test_causal_prism_world.c
    test_causal_scene.c
    test_causal_rod.c
    test_collision.c
    test_compat.c
    test_compound.c
    test_container.c
    test_determinism.c
    test_distance.c
    test_dynamic_tree.c
    test_hash.c
    test_height_field.c
    test_hull.c
    test_id.c
    test_joint.c
    test_large_world.c
    test_macros.h
    test_manifold.c
    test_math.c
    test_mesh.c
	test_mover.c
    test_name_cache.c
    test_recording.c
    test_relativistic_determinism.c
    test_relativistic_fallback.c
    test_relativistic_frames.c
    test_relativistic_impact.c
    test_relativistic_ray.c
	test_relativistic_query.c
    test_relativity.c
    test_restitution.c
    test_sat.c
    test_shape.c
    test_table.c
    test_world.c
)

add_executable(test ${RBOX3D_TEST_FILES})

set_target_properties(test PROPERTIES
    C_STANDARD 17
    C_STANDARD_REQUIRED YES
    C_EXTENSIONS NO
)

if(RBOX3D_COMPILE_WARNING_AS_ERROR)
    set_target_properties(test PROPERTIES COMPILE_WARNING_AS_ERROR ON)
endif()

# Special access to ReBox3d internals for testing. The internal headers select the SIMD path
# from the build configuration, so the tests must see the same selection as the library.
target_include_directories(test PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_compile_definitions(test PRIVATE ${RBOX3D_SIMD_DEFINITIONS})
target_compile_options(test PRIVATE ${RBOX3D_SIMD_OPTIONS})

if(RBOX3D_VALIDATE)
	target_compile_definitions(test PRIVATE RBOX3D_VALIDATE)
endif()

target_link_libraries(test PRIVATE rebox3d shared)

source_group(TREE "${CMAKE_CURRENT_SOURCE_DIR}" PREFIX "" FILES ${RBOX3D_TEST_FILES})
