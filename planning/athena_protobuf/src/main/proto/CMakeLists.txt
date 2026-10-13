file(GLOB PROTO_FILES ${CMAKE_CURRENT_SOURCE_DIR}/*.proto)

set(PROTO_GEN_DIR ${CMAKE_CURRENT_BINARY_DIR}/generated)
file(MAKE_DIRECTORY ${PROTO_GEN_DIR}/athena_protobuf)

add_library(proto SHARED)

protobuf_generate(
  TARGET proto
  LANGUAGE cpp
  PROTOS ${PROTO_FILES}
  IMPORT_DIRS ${CMAKE_CURRENT_SOURCE_DIR}
  PROTOC_OUT_DIR ${PROTO_GEN_DIR}/athena_protobuf
)

target_include_directories(proto PUBLIC
  $<BUILD_INTERFACE:${PROTO_GEN_DIR}>
  $<BUILD_INTERFACE:${PROTO_GEN_DIR}/athena_protobuf>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(proto PUBLIC protobuf::libprotobuf)

install(DIRECTORY ${PROTO_GEN_DIR}/athena_protobuf/
  DESTINATION include/athena_protobuf
  FILES_MATCHING PATTERN "*.pb.h"
)