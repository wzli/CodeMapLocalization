set(CORE_DIR "${CMAKE_CURRENT_LIST_DIR}/../../../core")

set(srcs
    "${CORE_DIR}/src/cm2_index.c"
    "${CORE_DIR}/src/cm2_map_index.c"
    "${CORE_DIR}/src/cm2_carrier.c"
    "${CORE_DIR}/src/cm2_decoder.c"
    "${CORE_DIR}/src/cm2_vo.c"
    "${CORE_DIR}/src/cm2_pipeline.c"
    "cm2_fft_esp32.c"
)

idf_component_register(
    SRCS ${srcs}
    INCLUDE_DIRS "${CORE_DIR}/include"
    PRIV_REQUIRES espressif__esp-dsp
)

target_compile_options(${COMPONENT_LIB} PRIVATE
    -std=gnu99
    -Wall
    -Wextra
    -Werror=double-promotion
    -Wstack-usage=3072
    -O3
)
