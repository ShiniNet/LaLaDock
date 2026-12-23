add_subdirectory(zmk/sdc)

if(CONFIG_LALADOCK_LLPM)
  target_sources(app PRIVATE zmk/llpm/src/llpm_transport.c)
endif()

if(CONFIG_LALADOCK_TELEMETRY)
  zephyr_library()
  zephyr_library_include_directories(zmk/telemetry/include)
  zephyr_library_sources(zmk/telemetry/src/telemetry_service.c)
endif()
