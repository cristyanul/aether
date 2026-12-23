set(REPO "${CMAKE_CURRENT_LIST_DIR}/../../..")

idf_component_register(
    SRCS "main.c" "${REPO}/main/cfo_core.c" "${REPO}/main/spec_core.c" "${REPO}/sentinel_s3/main/cfo_ddc_s3.S"
    INCLUDE_DIRS "${REPO}/main"
)

# As in sentinel_s3/main/CMakeLists.txt.
set_source_files_properties("main.c" "${REPO}/main/cfo_core.c" "${REPO}/main/spec_core.c"
    PROPERTIES COMPILE_OPTIONS "-O2;-ffast-math")
