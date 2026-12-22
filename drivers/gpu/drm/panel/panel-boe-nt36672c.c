// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Osilvfe <osilvfe@gmail.com>

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>

#include <drm/display/drm_dsc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

struct boe_nt36672c {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[3];
	/* Serialize backlight writes with panel initialization and power-off. */
	struct mutex lock;
	bool prepared;
	bool is_rmx2111_jdi;
};

static inline struct boe_nt36672c *to_boe_nt36672c(struct drm_panel *panel)
{
	return container_of(panel, struct boe_nt36672c, panel);
}

/*
 * BOE table from PECM30 LK, SHA256
 * 86516aa34719a3532b207cef8a8ec9dde2c0dd7b49aae143fa60eec07cd8b283,
 * file offset 0xeab8c (80 entries). This is distinct from the JDI panel.
 */
static void rmx2111_jdi_nt36672c_init(struct mipi_dsi_multi_context *ctx)
{
	mipi_dsi_generic_write_seq_multi(ctx, 0xFF, 0x10);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFB, 0x01);
	mipi_dsi_generic_write_seq_multi(ctx, 0xB0, 0x00);
	mipi_dsi_generic_write_seq_multi(ctx, 0xC2, 0x1B, 0xA0);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFF, 0x20);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFB, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x01, 0x66);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x06, 0x40);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x07, 0x38);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x18, 0x77);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x1B, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x2F, 0x83);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x69, 0x91);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x95, 0xD1);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x96, 0xD1);
	mipi_dsi_generic_write_seq_multi(ctx, 0xF2, 0x65);
	mipi_dsi_generic_write_seq_multi(ctx, 0xF3, 0x74);
	mipi_dsi_generic_write_seq_multi(ctx, 0xF4, 0x65);
	mipi_dsi_generic_write_seq_multi(ctx, 0xF5, 0x74);
	mipi_dsi_generic_write_seq_multi(ctx, 0xF6, 0x65);
	mipi_dsi_generic_write_seq_multi(ctx, 0xF7, 0x74);
	mipi_dsi_generic_write_seq_multi(ctx, 0xF8, 0x65);
	mipi_dsi_generic_write_seq_multi(ctx, 0xF9, 0x74);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFF, 0x23);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFB, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x00, 0x80);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x05, 0x2d);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x06, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x07, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x08, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x09, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x11, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x12, 0x95);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x15, 0x68);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x16, 0x0B);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0A, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0B, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0C, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0D, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xA0, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x30, 0xFA);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x31, 0xF9);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x32, 0xF7);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x33, 0xF5);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x34, 0xF3);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x35, 0xEC);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x36, 0xEA);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x37, 0xE8);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x38, 0xDD);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x39, 0xDA);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x3A, 0xD8);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x3B, 0xD6);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x3D, 0xD4);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x3F, 0xD2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x40, 0xCF);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x41, 0xCC);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x45, 0xE2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x46, 0xDC);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x47, 0xCD);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x48, 0xC5);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x49, 0xBB);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4A, 0xB3);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4B, 0xB1);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4C, 0xB0);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4D, 0xAB);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4E, 0xAA);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4F, 0xA7);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x50, 0xA1);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x51, 0x9B);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x52, 0x97);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x53, 0x92);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x54, 0x89);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x58, 0xDF);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x59, 0xDA);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x5A, 0xCA);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x5B, 0xC2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x5C, 0xB4);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x5D, 0xAB);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x5E, 0xA9);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x5F, 0xA8);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x60, 0xA7);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x61, 0xA6);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x62, 0xA0);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x63, 0x98);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x64, 0x90);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x65, 0x8A);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x66, 0x84);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x67, 0x77);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6F, 0x00);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFF, 0x24);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFB, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x01, 0x0F);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x03, 0x0C);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x05, 0x1D);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x08, 0x2F);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x09, 0x2E);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0A, 0x2D);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0B, 0x2C);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x11, 0x17);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x12, 0x13);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x13, 0x15);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x15, 0x14);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x16, 0x16);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x17, 0x18);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x1B, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x1D, 0x1D);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x20, 0x2F);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x21, 0x2E);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x22, 0x2D);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x23, 0x2C);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x29, 0x17);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x2A, 0x13);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x2B, 0x15);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x2F, 0x14);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x30, 0x16);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x31, 0x18);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x32, 0x04);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x34, 0x10);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x35, 0x1F);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x36, 0x1F);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x37, 0x20);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4D, 0x1B);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4E, 0x4B);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4F, 0x4B);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x53, 0x4B);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x71, 0x30);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x79, 0x11);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x7A, 0x82);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x7B, 0x96);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x7D, 0x04);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x80, 0x04);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x81, 0x04);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x82, 0x13);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x84, 0x31);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x85, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x86, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x87, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x90, 0x13);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x92, 0x31);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x93, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x94, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x95, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9C, 0xF4);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9D, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xA0, 0x16);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xA2, 0x16);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xA3, 0x02);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xA4, 0x04);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xA5, 0x04);
	mipi_dsi_generic_write_seq_multi(ctx, 0xC6, 0xC0);
	mipi_dsi_generic_write_seq_multi(ctx, 0xC9, 0x00);
	mipi_dsi_generic_write_seq_multi(ctx, 0xD9, 0x80);
	mipi_dsi_generic_write_seq_multi(ctx, 0xE9, 0x02);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFF, 0x25);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFB, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x18, 0x22);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x19, 0xE4);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x21, 0x40);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x66, 0xD8);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x68, 0x50);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x69, 0x10);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6B, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6D, 0x0D);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6E, 0x48);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x72, 0x41);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x73, 0x4A);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x74, 0xD0);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x77, 0x62);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x79, 0x7F);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x7D, 0x03);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x7E, 0x15);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x7F, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x84, 0x4D);
	mipi_dsi_generic_write_seq_multi(ctx, 0xCF, 0x80);
	mipi_dsi_generic_write_seq_multi(ctx, 0xD6, 0x80);
	mipi_dsi_generic_write_seq_multi(ctx, 0xD7, 0x80);
	mipi_dsi_generic_write_seq_multi(ctx, 0xEF, 0x20);
	mipi_dsi_generic_write_seq_multi(ctx, 0xF0, 0x84);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFF, 0x26);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFB, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x15, 0x04);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x80, 0x05);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x81, 0x16);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x83, 0x02);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x84, 0x03);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x85, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x86, 0x03);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x87, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x88, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x8A, 0x1A);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x8B, 0x11);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x8C, 0x24);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x8E, 0x42);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x8F, 0x11);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x90, 0x11);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x91, 0x11);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9A, 0x81);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9B, 0x03);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9C, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9D, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9E, 0x00);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFF, 0x27);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFB, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x01, 0x60);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x20, 0x81);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x21, 0xE7);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x25, 0x82);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x26, 0x1F);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6E, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6F, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x70, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x71, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x72, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x75, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x76, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x77, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x7D, 0x09);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x7E, 0x5F);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x80, 0x23);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x82, 0x09);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x83, 0x5F);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x88, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x89, 0x10);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xA5, 0x10);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xA6, 0x23);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xA7, 0x01);
	mipi_dsi_generic_write_seq_multi(ctx, 0xB6, 0x40);
	mipi_dsi_generic_write_seq_multi(ctx, 0xE3, 0x02);
	mipi_dsi_generic_write_seq_multi(ctx, 0xE4, 0xDA);
	mipi_dsi_generic_write_seq_multi(ctx, 0xE5, 0x01);
	mipi_dsi_generic_write_seq_multi(ctx, 0xE6, 0x6D);
	mipi_dsi_generic_write_seq_multi(ctx, 0xE9, 0x03);
	mipi_dsi_generic_write_seq_multi(ctx, 0xEA, 0x2F);
	mipi_dsi_generic_write_seq_multi(ctx, 0xEB, 0x01);
	mipi_dsi_generic_write_seq_multi(ctx, 0xEC, 0x98);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFF, 0x2A);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFB, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x00, 0x91);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x03, 0x20);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x07, 0x52);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0A, 0x70);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0C, 0x06);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0D, 0x40);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0E, 0x02);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0F, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x11, 0x58);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x15, 0x0E);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x16, 0x9B);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x19, 0x0E);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x1A, 0x6F);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x1B, 0x14);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x1D, 0x36);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x1E, 0x54);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x1F, 0x54);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x20, 0x54);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x28, 0xFD);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x29, 0x0B);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x2A, 0x60);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x2B, 0x03);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x2D, 0x08);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x2F, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x30, 0x47);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x31, 0x48);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x33, 0x34);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x34, 0xFF);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x35, 0x2F);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x36, 0x75);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x37, 0xFA);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x38, 0x33);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x39, 0x71);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x3A, 0x47);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x46, 0x40);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x47, 0x02);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4A, 0xF0);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4E, 0x0E);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4F, 0x9B);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x52, 0x0E);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x53, 0x6F);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x54, 0x14);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x56, 0x36);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x57, 0x7E);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x58, 0x7E);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x59, 0x7E);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x60, 0x80);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x61, 0xC7);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x62, 0x03);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x63, 0xF3);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x64, 0x03);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x65, 0x05);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x66, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x67, 0x04);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x68, 0x8A);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6A, 0x0F);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6B, 0xC9);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6C, 0x20);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6D, 0xE3);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6E, 0xC6);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6F, 0x22);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x70, 0xE1);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x71, 0x04);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x7A, 0x07);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x7B, 0x40);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x7C, 0x02);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x7D, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x7F, 0x2C);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x83, 0x0F);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x84, 0x12);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x87, 0x0E);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x88, 0xE6);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x89, 0x14);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x8B, 0x36);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x8C, 0x3A);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x8D, 0x3C);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x8E, 0x3A);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x95, 0x80);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x96, 0xFD);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x97, 0x14);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x98, 0x32);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x99, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9A, 0x08);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9B, 0x02);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9C, 0x4C);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9D, 0xB1);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9F, 0x75);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xA0, 0xFF);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xA2, 0x42);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xA3, 0x6F);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xA4, 0xF9);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xA5, 0x47);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xA6, 0x6A);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xA7, 0x4C);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFF, 0x2B);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFB, 0x01);
	mipi_dsi_generic_write_seq_multi(ctx, 0xB7, 0x06);
	mipi_dsi_generic_write_seq_multi(ctx, 0xB8, 0x03);
	mipi_dsi_generic_write_seq_multi(ctx, 0xC0, 0x03);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFF, 0x2C);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFB, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x00, 0x02);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x01, 0x02);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x03, 0x16);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x04, 0x16);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x05, 0x16);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0D, 0x1F);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0E, 0x1F);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x16, 0x1B);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x17, 0x4B);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x18, 0x4B);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x19, 0x4B);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x2A, 0x03);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4D, 0x16);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4E, 0x03);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4F, 0x2E);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x53, 0x02);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x54, 0x02);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x55, 0x02);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x56, 0x0E);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x58, 0x0E);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x59, 0x0E);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x61, 0x1F);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x62, 0x1F);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6A, 0x14);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6B, 0x34);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6C, 0x34);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6D, 0x34);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x7E, 0x03);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9D, 0x0F);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9E, 0x03);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9F, 0x00);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFF, 0xE0);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFB, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x35, 0x82);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFF, 0xF0);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFB, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x5A, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x1C, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x33, 0x01);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFF, 0xD0);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFB, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x53, 0x22);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x54, 0x02);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFF, 0xC0);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFE, 0xC0);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFB, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9C, 0x11);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9D, 0x11);
	mipi_dsi_generic_write_seq_multi(ctx, 0xFF, 0x10);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x35, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x53, 0x24);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x55, 0x00);
}

static void boe_nt36672c_init(struct mipi_dsi_multi_context *ctx)
{
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0x23);
	mipi_dsi_msleep(ctx, 1);
	mipi_dsi_generic_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x00, 0x80);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x06, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x07, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x08, 0x02);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x09, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x10, 0x82);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x11, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x12, 0x95);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x15, 0x68);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x16, 0x0b);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x30, 0xff);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x31, 0xfd);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x32, 0xfa);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x33, 0xf7);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x34, 0xf4);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x35, 0xf0);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x36, 0xed);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x37, 0xec);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x38, 0xeb);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x39, 0xea);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x3a, 0xe9);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x3b, 0xe8);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x3d, 0xe7);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x3f, 0xe6);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x40, 0xe5);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x41, 0xe4);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x45, 0xff);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x46, 0xfa);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x47, 0xf2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x48, 0xe8);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x49, 0xe4);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4a, 0xdc);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4b, 0xd7);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4c, 0xd5);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4d, 0xd3);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4e, 0xd2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4f, 0xd0);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x50, 0xce);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x51, 0xcd);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x52, 0xcb);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x53, 0xc6);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x54, 0xc3);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xa0, 0x11);
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0xf0);
	mipi_dsi_generic_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_generic_write_seq_multi(ctx, 0xd2, 0x52);
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0x10);
	mipi_dsi_generic_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_generic_write_seq_multi(ctx, 0xb0, 0x00);
	mipi_dsi_generic_write_seq_multi(ctx, 0xc0, 0x03);
	mipi_dsi_generic_write_seq_multi(ctx, 0xc1, 0x89, 0x28, 0x00, 0x08, 0x00, 0xaa, 0x02, 0x0e,
					 0x00, 0x2b, 0x00, 0x07, 0x0d, 0xb7, 0x0c, 0xb7);
	mipi_dsi_generic_write_seq_multi(ctx, 0xc2, 0x1b, 0xa0);
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0xe0);
	mipi_dsi_generic_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x35, 0x82);
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0xf0);
	mipi_dsi_generic_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x1c, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x33, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x5a, 0x00);
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0xd0);
	mipi_dsi_generic_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x53, 0x22);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x54, 0x02);
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0xc0);
	mipi_dsi_generic_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9c, 0x11);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9d, 0x11);
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0x10);
	mipi_dsi_generic_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x35, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x53, 0x24);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x55, 0x01);
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0x10);
	mipi_dsi_generic_write_seq_multi(ctx, 0xfb, 0x01);
	/*
	 * Exit sleep mode (0x11). Per MIPI DCS & NT36672C specifications, wait at least
	 * 120 ms for internal charge pumps and analog voltages to fully stabilize
	 * before commanding display on (0x29).
	 */
	mipi_dsi_dcs_write_seq_multi(ctx, 0x11);
	mipi_dsi_msleep(ctx, 120);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x29);
	mipi_dsi_msleep(ctx, 70);
}

static void boe_nt36672c_off(struct mipi_dsi_multi_context *ctx)
{
	mipi_dsi_dcs_set_display_off_multi(ctx);
	mipi_dsi_msleep(ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(ctx);
	mipi_dsi_msleep(ctx, 120);
}

static int boe_nt36672c_power_off(struct boe_nt36672c *ctx)
{
	int i, ret, error = 0;

	/*
	 * Assert active-low reset before cutting supply rails, matching vendor
	 * jdi_unprepare().
	 */
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(2000, 3000);
	for (i = ARRAY_SIZE(ctx->supplies) - 1; i >= 0; i--) {
		ret = regulator_disable(ctx->supplies[i].consumer);
		if (ret) {
			dev_err(&ctx->dsi->dev, "Failed to disable %s: %d\n",
				ctx->supplies[i].supply, ret);
			if (!error)
				error = ret;
		}
		usleep_range(2000, 3000);
	}
	return error;
}

static int boe_nt36672c_power_on(struct boe_nt36672c *ctx)
{
	unsigned int i;
	int ret, error;

	/* vddio, positive bias, then negative bias; do not enable in parallel. */
	for (i = 0; i < ARRAY_SIZE(ctx->supplies); i++) {
		ret = regulator_enable(ctx->supplies[i].consumer);
		if (ret) {
			while (i) {
				i--;
				error = regulator_disable(ctx->supplies[i].consumer);
				if (error)
					dev_err(&ctx->dsi->dev, "Failed to disable %s: %d\n",
						ctx->supplies[i].supply, error);
				usleep_range(2000, 3000);
			}
			return ret;
		}
		usleep_range(2000, 3000);
	}
	usleep_range(10000, 11000);

	/*
	 * Hardware reset sequence for Novatek NT36672C:
	 * High (10ms) -> Low (5ms) -> High (10ms).
	 * Ensures DDIC analog bandgap and internal state machines are fully
	 * initialized out of sleep/power-on.
	 */
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);

	return 0;
}

static int boe_nt36672c_prepare(struct drm_panel *panel)
{
	struct boe_nt36672c *ctx = to_boe_nt36672c(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	u8 pm_pre = 0, pm_rst = 0, pm_11 = 0, power_mode = 0;
	int ret;

	mutex_lock(&ctx->lock);
	if (ctx->is_rmx2111_jdi) {
		int r0 = mipi_dsi_dcs_get_power_mode(ctx->dsi, &pm_pre);
		dev_info(&ctx->dsi->dev, "RMX2111 pre-reset 0x0a=0x%02x (ret=%d)\n", pm_pre, r0);
		if (!r0 && (pm_pre & 0x9c) == 0x9c) {
			unsigned int i;
			for (i = 0; i < ARRAY_SIZE(ctx->supplies); i++) {
				ret = regulator_enable(ctx->supplies[i].consumer);
				if (ret)
					goto unlock;
			}
			ctx->prepared = true;
			dev_info(&ctx->dsi->dev, "RMX2111 seamless handoff from LK (0x0a=0x%02x)\n", pm_pre);
			ret = 0;
			goto unlock;
		}
	}
	ret = boe_nt36672c_power_on(ctx);
	if (ret)
		goto unlock;

	if (ctx->is_rmx2111_jdi) {
		int r1 = mipi_dsi_dcs_get_power_mode(ctx->dsi, &pm_rst);
		dev_info(&ctx->dsi->dev, "RMX2111 post-reset 0x0a=0x%02x (ret=%d)\n", pm_rst, r1);
		rmx2111_jdi_nt36672c_init(&dsi_ctx);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x11);
		mipi_dsi_msleep(&dsi_ctx, 120);
		if (!dsi_ctx.accum_err) {
			int r2 = mipi_dsi_dcs_get_power_mode(ctx->dsi, &pm_11);
			dev_info(&ctx->dsi->dev, "RMX2111 post-0x11 0x0a=0x%02x (ret=%d)\n", pm_11, r2);
		}
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x29);
		mipi_dsi_msleep(&dsi_ctx, 70);
		ret = dsi_ctx.accum_err;
		if (!ret) {
			int r3 = mipi_dsi_dcs_get_power_mode(ctx->dsi, &power_mode);
			dev_info(&ctx->dsi->dev, "RMX2111 post-0x29 0x0a=0x%02x (ret=%d)\n", power_mode, r3);
		}
		if (ret)
			boe_nt36672c_power_off(ctx);
		else
			ctx->prepared = true;
		goto unlock;
	}

	boe_nt36672c_init(&dsi_ctx);
	ret = dsi_ctx.accum_err;
	if (!ret) {
		ret = mipi_dsi_dcs_get_power_mode(ctx->dsi, &power_mode);
		if (!ret && (power_mode & 0x9c) != 0x9c)
			ret = -EIO;
	}
	if (ret)
		boe_nt36672c_power_off(ctx);
	else {
		ctx->prepared = true;
		dev_info(&ctx->dsi->dev, "BOE initialized, DCS power mode 0x%02x\n", power_mode);
	}

unlock:
	mutex_unlock(&ctx->lock);
	return ret;
}

static int boe_nt36672c_unprepare(struct drm_panel *panel)
{
	struct boe_nt36672c *ctx = to_boe_nt36672c(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	int ret;

	mutex_lock(&ctx->lock);
	ctx->prepared = false;
	boe_nt36672c_off(&dsi_ctx);
	if (dsi_ctx.accum_err)
		dev_warn(&ctx->dsi->dev, "Failed to enter sleep: %d\n", dsi_ctx.accum_err);
	ret = boe_nt36672c_power_off(ctx);
	mutex_unlock(&ctx->lock);

	return ret;
}

static const struct drm_display_mode rmx2111_jdi_mode_60 = {
	.clock = 326420,
	.hdisplay = 1080,
	.hsync_start = 1080 + 356,
	.hsync_end = 1080 + 356 + 22,
	.htotal = 1080 + 356 + 22 + 22,
	.vdisplay = 2400,
	.vsync_start = 2400 + 1291,
	.vsync_end = 2400 + 1291 + 10,
	.vtotal = 2400 + 1291 + 10 + 10,
	.width_mm = 69,
	.height_mm = 150,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static const struct drm_display_mode rmx2111_jdi_mode_90 = {
	.clock = 326420,
	.hdisplay = 1080,
	.hsync_start = 1080 + 356,
	.hsync_end = 1080 + 356 + 22,
	.htotal = 1080 + 356 + 22 + 22,
	.vdisplay = 2400,
	.vsync_start = 2400 + 54,
	.vsync_end = 2400 + 54 + 10,
	.vtotal = 2400 + 54 + 10 + 10,
	.width_mm = 69,
	.height_mm = 150,
	.type = DRM_MODE_TYPE_DRIVER,
};

/* Project-20041 BOE default mode, with porches independently confirmed in LK. */
static const struct drm_display_mode boe_nt36672c_mode = {
	.clock = 326420,
	.hdisplay = 1080,
	.hsync_start = 1080 + 356,
	.hsync_end = 1080 + 356 + 22,
	.htotal = 1080 + 356 + 22 + 22,
	.vdisplay = 2400,
	.vsync_start = 2400 + 1275,
	.vsync_end = 2400 + 1275 + 10,
	.vtotal = 2400 + 1275 + 10 + 10,
	.width_mm = 68,
	.height_mm = 150,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

/* Same DSC and lane rate; the vendor 90 Hz mode only shortens VFP. */
static const struct drm_display_mode boe_nt36672c_mode_90 = {
	.clock = 326420,
	.hdisplay = 1080,
	.hsync_start = 1080 + 356,
	.hsync_end = 1080 + 356 + 22,
	.htotal = 1080 + 356 + 22 + 22,
	.vdisplay = 2400,
	.vsync_start = 2400 + 48,
	.vsync_end = 2400 + 48 + 10,
	.vtotal = 2400 + 48 + 10 + 10,
	.width_mm = 68,
	.height_mm = 150,
	.type = DRM_MODE_TYPE_DRIVER,
};

/*
 * Keep the BOE decoder's DSC 1.1 parameters, rather than recomputing the
 * standard 512-pixel transmit delay. The panel is programmed through C0/C1/C2
 * in the init table; it does not need an additional standard PPS packet.
 * RC thresholds and ranges match the vendor DSC encoder's 8-bpc defaults.
 */
static const struct drm_dsc_config boe_nt36672c_dsc = {
	.dsc_version_major = 1,
	.dsc_version_minor = 1,
	.line_buf_depth = 9,
	.bits_per_component = 8,
	.convert_rgb = true,
	.slice_count = 2,
	.slice_width = 540,
	.slice_height = 8,
	.pic_width = 1080,
	.pic_height = 2400,
	.bits_per_pixel = 8 << 4,
	.block_pred_enable = true,
	.initial_xmit_delay = 170,
	.initial_dec_delay = 526,
	.initial_scale_value = 32,
	.scale_increment_interval = 43,
	.scale_decrement_interval = 7,
	.first_line_bpg_offset = 12,
	.nfl_bpg_offset = 3511,
	.slice_bpg_offset = 3255,
	.initial_offset = 6144,
	.final_offset = 7072,
	.flatness_min_qp = 3,
	.flatness_max_qp = 12,
	.rc_model_size = 8192,
	.rc_edge_factor = 6,
	.rc_quant_incr_limit0 = 11,
	.rc_quant_incr_limit1 = 11,
	.rc_tgt_offset_high = 3,
	.rc_tgt_offset_low = 3,
	.mux_word_size = 48,
	.slice_chunk_size = 540,
	.rc_buf_thresh = {
		14, 28, 42, 56, 70, 84, 98, 105, 112, 119, 121, 123, 125, 126,
	},
	.rc_range_params = {
		{ 0, 4, 2 }, { 0, 4, 0 }, { 1, 5, 0 }, { 1, 6, 62 },
		{ 3, 7, 60 }, { 3, 7, 58 }, { 3, 7, 56 }, { 3, 8, 56 },
		{ 3, 9, 56 }, { 3, 10, 54 }, { 5, 11, 54 }, { 5, 12, 52 },
		{ 5, 13, 52 }, { 7, 13, 52 }, { 13, 15, 52 },
	},
};

static int boe_nt36672c_enable(struct drm_panel *panel)
{
	return backlight_enable(panel->backlight);
}

static int boe_nt36672c_disable(struct drm_panel *panel)
{
	return backlight_disable(panel->backlight);
}

static int boe_nt36672c_get_modes(struct drm_panel *panel,
				  struct drm_connector *connector)
{
	struct boe_nt36672c *ctx = to_boe_nt36672c(panel);
	struct drm_display_mode *mode_60, *mode_90;

	mode_60 = drm_mode_duplicate(connector->dev,
		ctx->is_rmx2111_jdi ? &rmx2111_jdi_mode_60 : &boe_nt36672c_mode);
	if (!mode_60)
		return -ENOMEM;
	drm_mode_set_name(mode_60);
	mode_60->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_probed_add(connector, mode_60);

	mode_90 = drm_mode_duplicate(connector->dev, ctx->is_rmx2111_jdi ? &rmx2111_jdi_mode_90 : &boe_nt36672c_mode_90);
	if (!mode_90)
		return 1;
	drm_mode_set_name(mode_90);
	mode_90->type = DRM_MODE_TYPE_DRIVER;
	drm_mode_probed_add(connector, mode_90);

	return 2;
}

static const struct drm_panel_funcs boe_nt36672c_panel_funcs = {
	.disable = boe_nt36672c_disable,
	.unprepare = boe_nt36672c_unprepare,
	.prepare = boe_nt36672c_prepare,
	.enable = boe_nt36672c_enable,
	.get_modes = boe_nt36672c_get_modes,
};

static int boe_nt36672c_backlight_update(struct backlight_device *bl)
{
	struct boe_nt36672c *ctx = bl_get_data(bl);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	unsigned int brightness = backlight_get_brightness(bl);
	int ret = 0;

	mutex_lock(&ctx->lock);
	if (ctx->prepared) {
		mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x10);
		mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
		ret = dsi_ctx.accum_err;
		if (!ret)
			ret = mipi_dsi_dcs_set_display_brightness_large(ctx->dsi, brightness);
	}
	mutex_unlock(&ctx->lock);
	return ret;
}

static const struct backlight_ops boe_nt36672c_backlight_ops = {
	.update_status = boe_nt36672c_backlight_update,
};

static int boe_nt36672c_probe(struct mipi_dsi_device *dsi)
{
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.max_brightness = 4095,
		.brightness = 2048,
	};
	struct device *dev = &dsi->dev;
	struct boe_nt36672c *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct boe_nt36672c, panel,
				   &boe_nt36672c_panel_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	mutex_init(&ctx->lock);
	ctx->dsi = dsi;
	ctx->is_rmx2111_jdi = (uintptr_t)device_get_match_data(dev);
	ctx->supplies[0].supply = "vddio";
	ctx->supplies[1].supply = "vsp";
	ctx->supplies[2].supply = "vsn";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ctx->supplies), ctx->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get supplies\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio), "Failed to get reset GPIO\n");

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->hs_rate = 1107000000;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE |
			  MIPI_DSI_MODE_LPM |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS;
	ctx->dsc = boe_nt36672c_dsc;
	dsi->dsc = &ctx->dsc;
	mipi_dsi_set_drvdata(dsi, ctx);

	ctx->panel.backlight =
		devm_backlight_device_register(dev, dev_name(dev), dev, ctx,
					       &boe_nt36672c_backlight_ops, &props);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to register DCS backlight\n");

	ctx->panel.prepare_prev_first = true;
	drm_panel_add(&ctx->panel);
	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");
	}
	return 0;
}

static void boe_nt36672c_remove(struct mipi_dsi_device *dsi)
{
	struct boe_nt36672c *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id boe_nt36672c_of_match[] = {
	{ .compatible = "boe,nt36672c", .data = (void *)0 },
	{ .compatible = "realme,rmx2111-jdi-nt36672c", .data = (void *)1 },
	{ }
};
MODULE_DEVICE_TABLE(of, boe_nt36672c_of_match);

static struct mipi_dsi_driver boe_nt36672c_driver = {
	.probe = boe_nt36672c_probe,
	.remove = boe_nt36672c_remove,
	.driver = {
		.name = "panel-boe-nt36672c",
		.of_match_table = boe_nt36672c_of_match,
	},
};
module_mipi_dsi_driver(boe_nt36672c_driver);

MODULE_AUTHOR("Osilvfe <osilvfe@gmail.com>");
MODULE_DESCRIPTION("BOE NT36672C 1080x2400 DSC DSI panel");
MODULE_LICENSE("GPL");
