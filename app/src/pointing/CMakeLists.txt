# Copyright (c) 2024 The ZMK Contributors
# SPDX-License-Identifier: MIT

target_sources_ifdef(CONFIG_ZMK_INPUT_LISTENER app PRIVATE input_listener.c)
target_sources_ifdef(CONFIG_ZMK_INPUT_PROCESSOR_TRANSFORM app PRIVATE input_processor_transform.c)
target_sources_ifdef(CONFIG_ZMK_INPUT_PROCESSOR_SCALER app PRIVATE input_processor_scaler.c)
target_sources_ifdef(CONFIG_ZMK_INPUT_PROCESSOR_TEMP_LAYER app PRIVATE input_processor_temp_layer.c)
target_sources_ifdef(CONFIG_ZMK_INPUT_PROCESSOR_CODE_MAPPER app PRIVATE input_processor_code_mapper.c)
target_sources_ifdef(CONFIG_ZMK_INPUT_PROCESSOR_BEHAVIORS app PRIVATE input_processor_behaviors.c)
target_sources_ifdef(CONFIG_ZMK_POINTING_SMOOTH_SCROLLING app PRIVATE resolution_multipliers.c)
target_sources_ifdef(CONFIG_ZMK_INPUT_SPLIT app PRIVATE input_split.c)
target_sources_ifdef(CONFIG_ZMK_PTP_USB_PROBE app PRIVATE ptp_usb_probe.c)
target_sources_ifdef(CONFIG_ZMK_PTP_BLE app PRIVATE ptp_ble.c ptp_ble_report.c)
if(CONFIG_ZMK_PTP_BLE OR CONFIG_ZMK_PTP_USB_PROBE)
  target_sources(app PRIVATE ptp_usb_report.c ptp_contacts.c)
endif()
target_sources_ifdef(CONFIG_ZMK_PTP_CENTRAL app PRIVATE ptp_central.c ptp_frame.c ptp_stream.c)
target_sources_ifdef(CONFIG_ZMK_PTP_SOURCE_DRIVER app PRIVATE ptp_source.c ptp_frame.c)
target_sources_ifdef(CONFIG_ZMK_PTP_SOURCE_SYNTHETIC app PRIVATE ptp_source.c ptp_frame.c)
