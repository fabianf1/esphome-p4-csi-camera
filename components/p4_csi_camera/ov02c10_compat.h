// Compatibility defines for the OV02C10 sensor driver
//
// ESPHome copies only source files (.c/.cpp/.h) into the build tree, so this
// component's Kconfig is NOT processed by the ESP-IDF build system. The
// CONFIG_CAMERA_OV02C10* symbols that the driver references must therefore be
// supplied here. The subset that also matters to the IDF build itself is set
// via add_idf_sdkconfig_option() in __init__.py.

#pragma once

// Config options that would normally come from Kconfig
#ifndef CONFIG_CAMERA_OV02C10
#define CONFIG_CAMERA_OV02C10 1
#endif

#ifndef CONFIG_CAMERA_OV02C10_AUTO_DETECT
#define CONFIG_CAMERA_OV02C10_AUTO_DETECT 1
#endif

#ifndef CONFIG_CAMERA_OV02C10_AUTO_DETECT_MIPI_INTERFACE_SENSOR
#define CONFIG_CAMERA_OV02C10_AUTO_DETECT_MIPI_INTERFACE_SENSOR 1
#endif

#ifndef CONFIG_CAMERA_OV02C10_MAX_SUPPORT
#define CONFIG_CAMERA_OV02C10_MAX_SUPPORT 1
#endif

#ifndef CONFIG_CAMERA_OV02C10_CSI_LINESYNC_ENABLE
#define CONFIG_CAMERA_OV02C10_CSI_LINESYNC_ENABLE 0
#endif

#ifndef CONFIG_CAMERA_OV02C10_MIPI_IF_FORMAT_INDEX_DAFAULT
#define CONFIG_CAMERA_OV02C10_MIPI_IF_FORMAT_INDEX_DAFAULT 0
#endif

// Not exposed as a Kconfig option; the OV02C10 has no autofocus actuator.
#ifndef CONFIG_CAMERA_OV02C10_ISP_AF_ENABLE
#define CONFIG_CAMERA_OV02C10_ISP_AF_ENABLE 0
#endif

// Register definitions (OV02C10_REG_END, OV02C10_REG_DELAY, OV02C10_REG_SENSOR_ID_H/L)
// are provided by ov02c10_regs.h, which the driver includes directly.
