set(NOMODEM "${CMAKE_CURRENT_LIST_DIR}/../vendor/NoModem")
set(CELL_SCAN "${NOMODEM}/apps/cell_scan/main")

idf_component_register(
    SRCS
        "main.c"
        "lte_sched.c"
        "sdr_cfo.c"
        "sdr_spec.c"
        "vtx_core.c"
        "../../main/spec_core.c"
        "sdr_tx.c"
        "../../main/sentinel_proto.c"
        "../../main/cfo_core.c"
        "cfo_ddc_s3.S"
        "../../main/sdr_tx_core.c"
        "${CELL_SCAN}/scan.c"
        "${CELL_SCAN}/pss.c"
        "${CELL_SCAN}/sss.c"
        "${CELL_SCAN}/synth.c"
        "${CELL_SCAN}/sib1.c"
    INCLUDE_DIRS
        "."
        "../../main"
        "${CELL_SCAN}"
    REQUIRES
        esp_sdr sdr_os lte_phy board_xtal esp_timer esp_driver_uart esp_driver_tsens nvs_flash
)

# lte_phy_internal.h (PHY worker start) is not in lte_phy's public include folder.
target_include_directories(${COMPONENT_LIB} PRIVATE "${NOMODEM}/components/lte_phy")

set_source_files_properties(
    "${CELL_SCAN}/pss.c"
    "${CELL_SCAN}/sss.c"
    "${CELL_SCAN}/synth.c"
    "sdr_cfo.c"
    "sdr_spec.c"
    "vtx_core.c"
    "../../main/spec_core.c"
    "sdr_tx.c"
    "../../main/cfo_core.c"
    "../../main/sdr_tx_core.c"
    PROPERTIES COMPILE_OPTIONS "-O2;-ffast-math"
)

# scan.c prints two lines per call, and there are now hundreds of calls an hour: main.c drops those.
set_source_files_properties("${CELL_SCAN}/scan.c" PROPERTIES
    COMPILE_DEFINITIONS "sdr_console_printf=lte_scan_printf")

# No function on the SDR path may have a large stack frame.
set_property(SOURCE "main.c" "lte_sched.c" "sdr_cfo.c" "sdr_spec.c" "vtx_core.c" "../../main/cfo_core.c" "../../main/spec_core.c"
    APPEND PROPERTY COMPILE_OPTIONS "-Wframe-larger-than=2048")
