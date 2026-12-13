/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Wiring of the sensors of lisbon (Motorola moto g60s) to the MT6785 SCP.
 *
 * The sensor pins (GPIO61..66) have to be in their SCP function (mode 2) for
 * SCP I2C0 and SPI2 to reach the sensors. The axes of the events follow the Android convention (x right, y up,
 * z out of the screen); a mounting direction maps the axes of a sensor onto
 * them (see directions[] in sensors.c).
 */
#ifndef BOARD_H
#define BOARD_H

/* TDK InvenSense ICM-4N607 accelerometer and gyroscope */
#define ICM_SPI_BUS		2
#define IMU_DIRECTION		0

/* MEMSIC MMC5603 magnetometer */
#define MMC_BUS			0
#define MMC_ADDR		0x30
#define MAG_DIRECTION		2

/* ams TMD2755 ambient light and proximity sensor */
#define TMD_BUS			0
#define TMD_ADDR		0x39

#endif
