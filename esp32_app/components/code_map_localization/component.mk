COMPONENT_ADD_INCLUDEDIRS := include include/impl include/micro_image_utils include/micro_image_utils/tests
COMPONENT_SRCDIRS := . src src/micro_image_utils src/tests src/micro_image_utils/tests
COMPONENT_SRCEXCLUDE := src/micro_image_utils/mfft.c
CFLAGS += -Wall -Wextra -Werror=double-promotion -Ofast
