if(CONFIG_BT_LL_SOFTDEVICE)
  if(NOT DEFINED NRF_SDC_DIR)
    set(NRF_SDC_DIR "${ZEPHYR_BASE}/../nrf-sdc")
  endif()
  if(NOT DEFINED NRFXLIB_DIR)
    set(NRFXLIB_DIR "${ZEPHYR_BASE}/../nrfxlib")
  endif()

  if(NOT EXISTS "${NRF_SDC_DIR}/subsys/bluetooth/controller/hci_driver.c")
    message(FATAL_ERROR
      "NRF_SDC_DIR (${NRF_SDC_DIR}) not found. "
      "Run scripts/sync-west.ps1 to sparse-checkout sdk-nrf v2.9.0 SDC/MPSL glue.")
  endif()

  if(CONFIG_BT_LL_SOFTDEVICE_PERIPHERAL)
    set(SDC_VARIANT peripheral)
  elseif(CONFIG_BT_LL_SOFTDEVICE_CENTRAL)
    set(SDC_VARIANT central)
  else()
    set(SDC_VARIANT multirole)
  endif()

  set(MPSL_LIB "${NRFXLIB_DIR}/mpsl/lib/${CONFIG_MPSL_LIB_DIR}/${CONFIG_MPSL_LIB_FLOAT_ABI_DIR}/libmpsl.a")
  set(MPSL_FEM_COMMON_LIB "${NRFXLIB_DIR}/mpsl/fem/common/lib/${CONFIG_MPSL_LIB_DIR}/${CONFIG_MPSL_LIB_FLOAT_ABI_DIR}/libmpsl_fem_common.a")
  set(SDC_LIB "${NRFXLIB_DIR}/softdevice_controller/lib/${CONFIG_MPSL_LIB_DIR}/${CONFIG_MPSL_LIB_FLOAT_ABI_DIR}/libsoftdevice_controller_${SDC_VARIANT}.a")

  zephyr_library_named(laladock_sdc)

  target_include_directories(zephyr_interface BEFORE INTERFACE
    ${NRF_SDC_DIR}/drivers/mpsl/clock_control
  )

  zephyr_include_directories(
    ${NRFXLIB_DIR}/softdevice_controller/include
  )

  zephyr_library_include_directories(
    ${NRFXLIB_DIR}/mpsl/include
    ${NRFXLIB_DIR}/mpsl/include/protocol
    ${NRF_SDC_DIR}/include
    ${NRF_SDC_DIR}/lib/multithreading_lock
    ${NRF_SDC_DIR}/subsys/bluetooth/controller
    ${ZEPHYR_BASE}/drivers/flash
  )

  zephyr_library_sources(
    ${NRF_SDC_DIR}/lib/multithreading_lock/multithreading_lock.c
    ${NRF_SDC_DIR}/subsys/mpsl/init/mpsl_init.c
    ${NRF_SDC_DIR}/drivers/mpsl/clock_control/nrfx_clock_mpsl.c
    ${NRF_SDC_DIR}/subsys/bluetooth/controller/hci_driver.c
    ${NRF_SDC_DIR}/subsys/bluetooth/controller/hci_internal.c
  )

  zephyr_library_sources_ifdef(
    CONFIG_SOC_FLASH_NRF_RADIO_SYNC_MPSL
    ${NRF_SDC_DIR}/drivers/mpsl/flash_sync/flash_sync_mpsl.c
  )

  zephyr_library_sources_ifdef(
    CONFIG_BT_CTLR_CRYPTO
    ${NRF_SDC_DIR}/subsys/bluetooth/controller/crypto.c
  )

  zephyr_library_sources_ifdef(
    CONFIG_BT_CTLR_ECDH
    ${NRF_SDC_DIR}/subsys/bluetooth/controller/ecdh.c
  )

  zephyr_library_link_libraries(
    subsys__bluetooth
    ${SDC_LIB}
    ${MPSL_LIB}
    ${MPSL_FEM_COMMON_LIB}
  )
endif()
