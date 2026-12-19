/*
 * SPDX-FileCopyrightText: 2026 esp_cam_sensor_imx contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * OV64A40 register map. Register addresses and semantics were taken from the
 * public Omnivision OV64A40 register documentation and the Linux kernel driver
 * (drivers/media/i2c/0v64a40.c, GPL-2.0). 
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/* Sentinels used inside ov64a40_reginfo_t arrays */
#define OV64A40_REG_END             0xffff  /*!< marks end of a register array   */
#define OV64A40_REG_DELAY           0xfffe  /*!< .val is a delay in milliseconds */

/* Identification */
#define OV64A40_REG_CHIP_ID         0x300a  /*!< 16-bit chip id, big endian */
#define OV64A40_CHIP_ID             0x6441
#define OV64A40_REG_SW_RESET        0x0103  /*!< bit0 = software reset */

#define OV64A40_REG_PLL1_PRE_DIV0	 0x0301
#define OV64A40_REG_PLL1_PRE_DIV	 0x0303
#define OV64A40_REG_PLL1_MULTIPLIER	 0x0304
#define OV64A40_REG_PLL1_M_DIV		 0x0307
#define OV64A40_REG_PLL2_SEL_BAK_SA1 0x0320
#define OV64A40_REG_PLL2_PRE_DIV	 0x0323
#define OV64A40_REG_PLL2_MULTIPLIER	 0x0324
#define OV64A40_REG_PLL2_PRE_DIV0	 0x0326
#define OV64A40_REG_PLL2_DIVDAC		 0x0329
#define OV64A40_REG_PLL2_DIVSP		 0x032d
#define OV64A40_REG_PLL2_DACPREDIV	 0x032e

/* Helpers: split a 16-bit value into two 8-bit register writes */
#define OV64A40_HI(v)  (((v) >> 8) & 0xFF)
#define OV64A40_LO(v)  ((v) & 0xFF)

// windowing
#define OV64A40_REG_X_ADD_STA_H	    0x3800
#define OV64A40_REG_X_ADD_STA_L	    0x3801
#define OV64A40_REG_Y_ADD_STA_H	    0x3802
#define OV64A40_REG_Y_ADD_STA_L	    0x3803
#define OV64A40_REG_X_ADD_END_H	    0x3804
#define OV64A40_REG_X_ADD_END_L	    0x3805
#define OV64A40_REG_Y_ADD_END_H	    0x3806
#define OV64A40_REG_Y_ADD_END_L	    0x3807
#define OV64A40_REG_X_OUTPUT_SIZE_H	0x3808
#define OV64A40_REG_X_OUTPUT_SIZE_L	0x3809
#define OV64A40_REG_Y_OUTPUT_SIZE_H	0x380a
#define OV64A40_REG_Y_OUTPUT_SIZE_L	0x380b
#define OV64A40_REG_X_OFFSET_H	    0x3810
#define OV64A40_REG_X_OFFSET_L	    0x3811
#define OV64A40_REG_Y_OFFSET_H	    0x3812
#define OV64A40_REG_Y_OFFSET_L	    0x3813

#define OV64A40_REG_TIMING_HTS_H	0x380c
#define OV64A40_REG_TIMING_HTS_L	0x380d
#define OV64A40_REG_TIMING_VTS_H	0x380e
#define OV64A40_REG_TIMING_VTS_L	0x380f

#define OV64A40_REG_X_INC	        0x3814
#define OV64A40_REG_Y_INC	        0x3815
#define OV64A40_ODD_INC_SHIFT		4
#define OV64A40_SKIPPING_CONFIG(_odd, _even) \
				(((_odd) << OV64A40_ODD_INC_SHIFT) | (_even))

#define OV64A40_REG_TIMING_CTRL_20	  0x3820
#define OV64A40_TIMING_CTRL_20_VFLIP  (1 << 2)
#define OV64A40_TIMING_CTRL_20_VBIN	  (1 << 1)

#define OV64A40_REG_TIMING_CTRL_21	  0x3821
#define OV64A40_TIMING_CTRL_21_HBIN	  (1 << 4)
#define OV64A40_TIMING_CTRL_21_HFLIP  (1 << 2)
#define OV64A40_TIMING_CTRL_21_DSPEED (1 << 0)
#define OV64A40_TIMING_CTRL_21_HBIN_CONF \
					(OV64A40_TIMING_CTRL_21_HBIN | \
					 OV64A40_TIMING_CTRL_21_DSPEED)

#define OV64A40_REG_SMIA		      0x0100
#define OV64A40_REG_SMIA_STREAMING	  (1 << 0)
#define OV64A40_REG_TEST_PATTERN      0x50c1
#define OV64A40_TEST_PATTERN_DISABLED 0x00
#define OV64A40_TEST_PATTERN_TYPE1    (1 << 0)

#define OV64A40_REG_MEC_LONG_GAIN	0x3508 // 16 bits
#define OV64A40_ANA_GAIN_MIN		0x80
#define OV64A40_ANA_GAIN_MAX		0x7ff
#define OV64A40_ANA_GAIN_DEFAULT	0x80

#define OV64A40_VTS_MAX             0xFFFFFF
#define OV64A40_REG_MEC_LONG_EXPO	0x3500 // 24 bits register
#define OV64A40_EXPOSURE_MIN		16
#define OV64A40_EXPOSURE_MARGIN		32
#define OV64A40_EXPOSURE_MAX        (OV64A40_VTS_MAX - OV64A40_EXPOSURE_MARGIN)
#define OV64A40_EXPOSURE_DEFAULT    0x04B0

/* Exposure / gain */
#define IMX219_REG_ANALOG_GAIN      0x0157  /*!< 8-bit, gain = 256/(256-code)      */
#define IMX219_REG_DIGITAL_GAIN_H   0x0158  /*!< 16-bit, 0x0100 = 1.0x            */
#define IMX219_REG_DIGITAL_GAIN_L   0x0159
#define IMX219_DGTL_GAIN_MIN        0x0100
#define IMX219_DGTL_GAIN_MAX        0x0fff
#define IMX219_DGTL_GAIN_DEFAULT    0x0100

#ifdef __cplusplus
}
#endif
