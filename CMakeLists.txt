file(READ "${CMAKE_CURRENT_LIST_DIR}/pack.json" PACK_JSON)
string(JSON PACK_NAME GET "${PACK_JSON}" name)

set(_GL_DIR "${CMAKE_CURRENT_LIST_DIR}/third_party/graph_layout")
set(_GL_SOURCES
	${_GL_DIR}/src/common/graph_def.cpp
	${_GL_DIR}/src/common/graph_def_splitter.cpp
	${_GL_DIR}/src/common/binary_indexed_tree.cpp
	${_GL_DIR}/src/directed/feedback_arcs.cpp
	${_GL_DIR}/src/directed/layer_assignment.cpp
	${_GL_DIR}/src/directed/cross_minimization.cpp
	${_GL_DIR}/src/directed/vertex_positioning.cpp
)

add_library(${PACK_NAME} STATIC
	src/rigGraphLayout.cpp
	src/rigGraphLayout.h
	src/GraphLayout.cpp
	src/GraphLayout.h
	${_GL_SOURCES}
)

target_link_libraries(${PACK_NAME} PUBLIC rigkit)
target_include_directories(${PACK_NAME} PUBLIC
	$<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/src>
)
target_include_directories(${PACK_NAME} PRIVATE
	${_GL_DIR}/include
)
target_compile_definitions(${PACK_NAME} PUBLIC RIGKIT_HAS_RIGGRAPHLAYOUT=1)

# Vendored CyberZHG/GraphLayout (MIT) - keep third-party warnings quiet.
if(MSVC)
	set_source_files_properties(${_GL_SOURCES} PROPERTIES COMPILE_OPTIONS "/W0")
else()
	set_source_files_properties(${_GL_SOURCES} PROPERTIES COMPILE_OPTIONS "-w")
endif()

message(STATUS "Configured pack: ${PACK_NAME} (Sugiyama DAG layout, MIT)")
