if(CONFIG_ZMK_SPLIT_ROLE_CENTRAL AND CONFIG_SERIAL)
  target_sources(app PRIVATE ${CMAKE_CURRENT_LIST_DIR}/deskos/uart_status_tx.c)
  target_include_directories(app PRIVATE ${CMAKE_CURRENT_LIST_DIR}/deskos)
endif()
