# SPDX-License-Identifier: Apache-2.0
zephyr_include_directories(include)
add_subdirectory(drivers)

# zephyr.efi: the image wrapped into the EFI loader (efi/), built after zephyr.bin.
if(CONFIG_VENTUNO_AP_EFI_IMAGE)
  dt_nodelabel(bi_node NODELABEL "zap_bootinfo")
  dt_reg_addr(bi_addr PATH "${bi_node}")
  dt_chosen(sram_node PROPERTY "zephyr,sram")
  dt_reg_addr(sram_addr PATH "${sram_node}")
  string(REGEX REPLACE "gcc$" "" ZAP_CROSS "${CMAKE_C_COMPILER}")
  set_property(GLOBAL APPEND PROPERTY extra_post_build_commands
    COMMAND ${CMAKE_CURRENT_LIST_DIR}/efi/build_efi.sh ${ZAP_CROSS}
      ${PROJECT_BINARY_DIR}/${KERNEL_ELF_NAME} ${PROJECT_BINARY_DIR}/${KERNEL_BIN_NAME}
      ${PROJECT_BINARY_DIR}/zephyr.efi ${sram_addr} ${CONFIG_VENTUNO_AP_REGION_SIZE} ${bi_addr}
      "${BOARD}${BOARD_QUALIFIERS}"
  )
  set_property(GLOBAL APPEND PROPERTY extra_post_build_byproducts ${PROJECT_BINARY_DIR}/zephyr.efi)
endif()
