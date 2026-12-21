# ISM-only transmit enforcement (post-build):
# Aether's ESP32-S3 SDR Sentinel allows guarded 2.4 GHz ISM TX (esp_sdr_tx_* /
# esp_sdr_dac_*) for CFO-synthesized decoys, bistatic RF sensing, closed-loop
# self-test, and 2.4 GHz CSS alerts.
# Licensed cellular/LTE uplink TX code MUST NEVER be linked into this image.
execute_process(COMMAND ${NM} ${ELF} OUTPUT_VARIABLE syms RESULT_VARIABLE rc)
if(NOT rc EQUAL 0)
  message(FATAL_ERROR "ism_tx_only: nm failed on ${ELF}")
endif()
string(REGEX MATCHALL " [TtWw] (s3_lte_attach[a-z0-9_]*|s3_lte_up[a-z0-9_]*|phy10_ul[a-z0-9_]*|phy10_prach[a-z0-9_]*|phy10_rach[a-z0-9_]*|lte20_ul[a-z0-9_]*|prach_gen[a-z0-9_]*|lte_ue_[a-z0-9_]*)\n" lte_tx "${syms}")
if(lte_tx)
  message(FATAL_ERROR "ism_tx_only: forbidden LTE uplink TX code linked into image:${lte_tx}")
endif()
