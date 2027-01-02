add_executable(sx1281_contract_test
               ${CMAKE_CURRENT_LIST_DIR}/sx1281_contract_test.cpp)
target_link_libraries(sx1281_contract_test PRIVATE xr)
add_test(NAME sx1281_contract_test COMMAND sx1281_contract_test)
set_tests_properties(sx1281_contract_test PROPERTIES TIMEOUT 10)
