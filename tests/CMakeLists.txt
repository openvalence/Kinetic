# The native suites. Green before every tag (CONTRIBUTING.md).
add_executable(test_kinetic2 test_kinetic2.cpp)
target_link_libraries(test_kinetic2 PRIVATE kinetic::kinetic2)
target_include_directories(test_kinetic2 PRIVATE third_party)
target_compile_options(test_kinetic2 PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-O2 -Wall -Wextra>)
add_test(NAME test_kinetic2 COMMAND test_kinetic2)

# The property cases at a forced pass cap (kin-pfbw): a run the cap stops
# renders no piece over a ceiling or past the window.
add_executable(test_kinetic2_cap4 test_kinetic2.cpp)
target_link_libraries(test_kinetic2_cap4 PRIVATE kinetic::kinetic2)
target_include_directories(test_kinetic2_cap4 PRIVATE third_party)
target_compile_definitions(test_kinetic2_cap4 PRIVATE KINETIC2_SLACK_CAP=4)
target_compile_options(test_kinetic2_cap4 PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-O2 -Wall -Wextra>)
add_test(NAME test_kinetic2_cap4 COMMAND test_kinetic2_cap4 -tc=property*)

# The garbage fuzz at a forced pass-once (kin-4eco): the knots after every
# passed knot built from the pass stay inside every ceiling and the window.
add_executable(test_kinetic2_once0 test_kinetic2.cpp)
target_link_libraries(test_kinetic2_once0 PRIVATE kinetic::kinetic2)
target_include_directories(test_kinetic2_once0 PRIVATE third_party)
target_compile_definitions(test_kinetic2_once0 PRIVATE KINETIC2_ONCE_AFTER=0)
target_compile_options(test_kinetic2_once0 PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-O2 -Wall -Wextra>)
add_test(NAME test_kinetic2_once0 COMMAND test_kinetic2_once0 -tc=garbage*)

# The handle renderer on its fixture scripts (handles_fixture.hpp, hand-kept).
add_executable(test_kinetic2_handles test_kinetic2_handles.cpp)
target_link_libraries(test_kinetic2_handles PRIVATE kinetic::kinetic2)
target_include_directories(test_kinetic2_handles PRIVATE third_party)
target_compile_options(test_kinetic2_handles PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-O2 -Wall -Wextra>)
add_test(NAME test_kinetic2_handles COMMAND test_kinetic2_handles)

# The solver's cost per submit (kin-ys0): counts under KINETIC2_STATS, never a
# test (it prints a table and always exits 0).
add_executable(bench_kinetic2 bench_kinetic2.cpp)
target_link_libraries(bench_kinetic2 PRIVATE kinetic::kinetic2)
target_compile_definitions(bench_kinetic2 PRIVATE KINETIC2_STATS)
target_compile_options(bench_kinetic2 PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-O2 -Wall -Wextra>)
