/*
 * Copyright © 2026 Karsten Vogt
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice (including the next
 * paragraph) shall be included in all copies or substantial portions of the
 * Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
 * THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 */

/*
 * Driver for the Cooler Master MM720 (USB 2516:0141).
 *
 * USE AT YOUR OWN RISK. This driver is based on reverse engineering of the
 * device, without documentation or support from Cooler Master, and has only
 * been tested on a single MM720. It writes to the mouse's configuration
 * memory (flash). As stated in the license above, the software is provided
 * "as is", without warranty of any kind, and the authors are not liable for
 * any damage resulting from its use, including damage to the device or loss
 * of its configuration.
 *
 * The configuration interface is USB interface 1 (HID usage page 0xFF00).
 * Every command is a 64-byte output report without report ID; the device
 * answers each command with a 64-byte input report that starts with the
 * same two bytes as the command.
 *
 *   41 80                     handshake
 *   52 <block> [index]        read a block
 *   51 <block> [index] ...    write a block (same layout as the read reply)
 *   50 55                     save the RAM configuration to flash
 *
 * Writes only change RAM; they are lost on power cycle unless 50 55 is sent.
 *
 * Blocks used here:
 *   40  performance: [4] active DPI stage, [6..12] DPI X and [13..19] DPI Y
 *       of the 7 stages, encoded as (dpi / 100) - 1
 *   F0  polling rate: [4] 0x01 = 1000 Hz, 0x02 = 500, 0x04 = 250, 0x08 = 125
 *   28  LED mode: [4] 0x00 static, 0x01 breathing, 0x02 cycle, 0xFE off
 *   2B  LED parameters of mode [4]: [5] speed, [6] flags, [9] brightness,
 *       [10..12] RGB
 *   18  binding slot [2] (0..19): [4] 0xB0 | button, [5] 0x3C when bound;
 *       FF 3F when empty. A button without a binding performs its factory
 *       function; a bound button performs the slot's stored action.
 *   19  binding slot name [2], ASCII, e.g. "(KB):ESC"
 *
 * The format of a slot's stored action is not known, so new key assignments
 * cannot be created. Buttons can be reset to their factory function, and a
 * key that is already stored in one of the slots can be moved to any button.
 *
 * See docs/PROTOCOL.md in the reverse-engineering notes for details.
 */

#include "config.h"

#include <assert.h>
#include <errno.h>
#include <poll.h>
#include <unistd.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "libratbag-private.h"
#include "libratbag-hidraw.h"

#define CM_REPORT_SIZE		64
#define CM_MAX_READS		8

#define CM_OP_HANDSHAKE		0x41
#define CM_OP_SAVE		0x50
#define CM_OP_WRITE		0x51
#define CM_OP_READ		0x52

#define CM_BLOCK_PERF		0x40
#define CM_BLOCK_RATE		0xF0
#define CM_BLOCK_LED_MODE	0x28
#define CM_BLOCK_LED_PARAMS	0x2B
#define CM_BLOCK_SLOT		0x18
#define CM_BLOCK_SLOT_NAME	0x19

#define CM_NUM_PROFILES		1
#define CM_NUM_RESOLUTIONS	7
#define CM_NUM_BUTTONS		6
#define CM_NUM_LEDS		1
#define CM_NUM_SLOTS		20

#define CM_DPI_MIN		100u
#define CM_DPI_MAX		16000u
#define CM_DPI_STEP		100
#define CM_NUM_DPIS		((CM_DPI_MAX - CM_DPI_MIN) / CM_DPI_STEP + 1)

#define CM_PERF_ACTIVE_STAGE	4
#define CM_PERF_DPI_X		6
#define CM_PERF_DPI_Y		13

#define CM_LED_STATIC		0x00
#define CM_LED_BREATHING	0x01
#define CM_LED_CYCLE		0x02
#define CM_LED_OFF		0xFE

#define CM_SLOT_TAG_BUTTON	0xB0
#define CM_SLOT_FLAGS_BOUND	0x3C
#define CM_SLOT_EMPTY_TAG	0xFF
#define CM_SLOT_EMPTY_FLAGS	0x3F

#define CM_BUTTON_DPI		5

struct cm_slot {
	uint8_t tag;		/* 0xB0 | button when bound */
	uint8_t flags;		/* 0x3C bound, 0x3F empty, 0xFF unavailable */
	unsigned int keycode;	/* parsed from the slot name, 0 if unknown */
};

struct cm_data {
	struct cm_slot slots[CM_NUM_SLOTS];
};

static const unsigned int cm_report_rates[] = { 125, 250, 500, 1000 };
static const uint8_t cm_report_rate_codes[] = { 0x08, 0x04, 0x02, 0x01 };

/* Key names as written into the slot name by the vendor software, "(KB):<name>" */
static const struct {
	const char *name;
	unsigned int keycode;
} cm_key_names[] = {
	{ "ESC", KEY_ESC },
	{ "SPACE", KEY_SPACE },
	{ "ENTER", KEY_ENTER },
	{ "TAB", KEY_TAB },
	{ "BACKSPACE", KEY_BACKSPACE },
	{ "F1", KEY_F1 }, { "F2", KEY_F2 }, { "F3", KEY_F3 }, { "F4", KEY_F4 },
	{ "F5", KEY_F5 }, { "F6", KEY_F6 }, { "F7", KEY_F7 }, { "F8", KEY_F8 },
	{ "F9", KEY_F9 }, { "F10", KEY_F10 }, { "F11", KEY_F11 }, { "F12", KEY_F12 },
};

static const unsigned int cm_letter_keys[26] = {
	KEY_A, KEY_B, KEY_C, KEY_D, KEY_E, KEY_F, KEY_G, KEY_H, KEY_I,
	KEY_J, KEY_K, KEY_L, KEY_M, KEY_N, KEY_O, KEY_P, KEY_Q, KEY_R,
	KEY_S, KEY_T, KEY_U, KEY_V, KEY_W, KEY_X, KEY_Y, KEY_Z,
};

static const unsigned int cm_digit_keys[10] = {
	KEY_0, KEY_1, KEY_2, KEY_3, KEY_4, KEY_5, KEY_6, KEY_7, KEY_8, KEY_9,
};

/*
 * hidraw hands every input report to every open file descriptor, so replies
 * to other clients of the interface (e.g. OpenRGB) queue up here too. Drop
 * them before sending a command so its reply is found.
 */
static void
cm_drain(struct ratbag_device *device)
{
	struct pollfd fds = { .fd = device->hidraw[0].fd, .events = POLLIN };
	uint8_t buf[CM_REPORT_SIZE];

	while (poll(&fds, 1, 0) > 0 && (fds.revents & POLLIN)) {
		if (read(fds.fd, buf, sizeof(buf)) <= 0)
			break;
	}
}

static int
cm_xfer(struct ratbag_device *device, const uint8_t *cmd, size_t len,
	uint8_t *reply)
{
	uint8_t out[CM_REPORT_SIZE + 1] = { 0 };
	uint8_t in[CM_REPORT_SIZE];
	int rc;

	assert(len >= 2 && len <= CM_REPORT_SIZE);

	/* out[0] is the report number: the device does not use report IDs */
	memcpy(out + 1, cmd, len);

	cm_drain(device);
	rc = ratbag_hidraw_output_report(device, out, sizeof(out));
	if (rc < 0)
		return rc;

	for (int i = 0; i < CM_MAX_READS; i++) {
		rc = ratbag_hidraw_read_input_report(device, in, sizeof(in), NULL);
		if (rc < 0)
			return rc;

		if (rc >= 2 && in[0] == cmd[0] && in[1] == cmd[1]) {
			if (reply) {
				memset(reply, 0, CM_REPORT_SIZE);
				memcpy(reply, in, rc);
			}
			return 0;
		}
	}

	log_error(device->ratbag, "coolermaster_mm720: no reply to command %02x %02x\n",
		  cmd[0], cmd[1]);
	return -EIO;
}

static int
cm_read(struct ratbag_device *device, uint8_t block, uint8_t index,
	uint8_t *reply)
{
	const uint8_t cmd[] = { CM_OP_READ, block, index };

	return cm_xfer(device, cmd, sizeof(cmd), reply);
}

static int
cm_handshake(struct ratbag_device *device)
{
	const uint8_t cmd[] = { CM_OP_HANDSHAKE, 0x80 };

	return cm_xfer(device, cmd, sizeof(cmd), NULL);
}

static int
cm_save(struct ratbag_device *device)
{
	const uint8_t cmd[] = { CM_OP_SAVE, 0x55 };

#ifdef COOLERMASTER_MM720_NO_SAVE
	/* development aid: keep changes in RAM, a power cycle reverts them */
	log_info(device->ratbag, "coolermaster_mm720: not saving to flash (COOLERMASTER_MM720_NO_SAVE)\n");
	return 0;
#endif
	return cm_xfer(device, cmd, sizeof(cmd), NULL);
}

static unsigned int
cm_raw_to_dpi(uint8_t raw)
{
	return (raw + 1) * CM_DPI_STEP;
}

static uint8_t
cm_dpi_to_raw(unsigned int dpi)
{
	dpi = min(max(dpi, CM_DPI_MIN), CM_DPI_MAX);

	return dpi / CM_DPI_STEP - 1;
}

static unsigned int
cm_parse_key_name(const char *label)
{
	const char *prefix = "(KB):";
	const char *name;

	if (strncmp(label, prefix, strlen(prefix)) != 0)
		return 0;

	name = label + strlen(prefix);

	for (size_t i = 0; i < ARRAY_LENGTH(cm_key_names); i++) {
		if (streq(name, cm_key_names[i].name))
			return cm_key_names[i].keycode;
	}

	if (strlen(name) == 1) {
		if (name[0] >= 'A' && name[0] <= 'Z')
			return cm_letter_keys[name[0] - 'A'];
		if (name[0] >= '0' && name[0] <= '9')
			return cm_digit_keys[name[0] - '0'];
	}

	return 0;
}

static int
cm_read_slots(struct ratbag_device *device)
{
	struct cm_data *drv_data = ratbag_get_drv_data(device);
	uint8_t reply[CM_REPORT_SIZE];
	char label[17];
	int rc;

	for (uint8_t i = 0; i < CM_NUM_SLOTS; i++) {
		struct cm_slot *slot = &drv_data->slots[i];

		rc = cm_read(device, CM_BLOCK_SLOT, i, reply);
		if (rc)
			return rc;

		slot->tag = reply[4];
		slot->flags = reply[5];
		slot->keycode = 0;

		if (slot->flags != CM_SLOT_FLAGS_BOUND)
			continue;

		rc = cm_read(device, CM_BLOCK_SLOT_NAME, i, reply);
		if (rc)
			return rc;

		/* the name is NUL-terminated, the rest of the reply is stale */
		memcpy(label, &reply[4], sizeof(label) - 1);
		label[sizeof(label) - 1] = '\0';
		slot->keycode = cm_parse_key_name(label);

		log_debug(device->ratbag,
			  "coolermaster_mm720: slot %u bound to button %u, '%s'\n",
			  i, slot->tag & 0x0f, label);
	}

	return 0;
}

/* Returns the slot that drives the button, or -1 for the factory function */
static int
cm_find_binding(const struct cm_data *drv_data, unsigned int button)
{
	for (int i = 0; i < CM_NUM_SLOTS; i++) {
		const struct cm_slot *slot = &drv_data->slots[i];

		if (slot->flags == CM_SLOT_FLAGS_BOUND &&
		    slot->tag == (CM_SLOT_TAG_BUTTON | button))
			return i;
	}

	return -1;
}

static int
cm_find_slot_for_key(const struct cm_data *drv_data, unsigned int keycode)
{
	for (int i = 0; i < CM_NUM_SLOTS; i++) {
		const struct cm_slot *slot = &drv_data->slots[i];

		if (slot->flags == CM_SLOT_FLAGS_BOUND && slot->keycode == keycode)
			return i;
	}

	return -1;
}

static void
cm_factory_action(unsigned int button, struct ratbag_button_action *action)
{
	if (button == CM_BUTTON_DPI) {
		action->type = RATBAG_BUTTON_ACTION_TYPE_SPECIAL;
		action->action.special = RATBAG_BUTTON_ACTION_SPECIAL_RESOLUTION_CYCLE_UP;
	} else {
		action->type = RATBAG_BUTTON_ACTION_TYPE_BUTTON;
		action->action.button = button + 1;
	}
}

static void
cm_set_button_from_slots(struct ratbag_button *button)
{
	struct cm_data *drv_data = ratbag_get_drv_data(button->profile->device);
	struct ratbag_button_action action = BUTTON_ACTION_UNKNOWN;
	int slot = cm_find_binding(drv_data, button->index);

	if (slot < 0) {
		cm_factory_action(button->index, &action);
		ratbag_button_set_action(button, &action);
	} else if (drv_data->slots[slot].keycode) {
		ratbag_button_macro_new_from_keycode(button,
						     drv_data->slots[slot].keycode,
						     0);
	} else {
		ratbag_button_set_action(button, &action);
	}
}

static int
cm_read_leds(struct ratbag_profile *profile)
{
	struct ratbag_device *device = profile->device;
	uint8_t mode_reply[CM_REPORT_SIZE];
	uint8_t params[CM_REPORT_SIZE];
	const uint8_t params_cmd_size = 5;
	uint8_t cmd[] = { CM_OP_READ, CM_BLOCK_LED_PARAMS, 0, 0, CM_LED_STATIC };
	struct ratbag_led *led;
	uint8_t mode;
	int rc;

	rc = cm_read(device, CM_BLOCK_LED_MODE, 0, mode_reply);
	if (rc)
		return rc;

	mode = mode_reply[4];
	if (mode == CM_LED_BREATHING || mode == CM_LED_CYCLE)
		cmd[4] = mode;

	rc = cm_xfer(device, cmd, params_cmd_size, params);
	if (rc)
		return rc;

	ratbag_profile_for_each_led(profile, led) {
		led->colordepth = RATBAG_LED_COLORDEPTH_RGB_888;
		ratbag_led_set_mode_capability(led, RATBAG_LED_OFF);
		ratbag_led_set_mode_capability(led, RATBAG_LED_ON);
		ratbag_led_set_mode_capability(led, RATBAG_LED_CYCLE);
		ratbag_led_set_mode_capability(led, RATBAG_LED_BREATHING);

		switch (mode) {
		case CM_LED_OFF:
			led->mode = RATBAG_LED_OFF;
			break;
		case CM_LED_BREATHING:
			led->mode = RATBAG_LED_BREATHING;
			break;
		case CM_LED_CYCLE:
			led->mode = RATBAG_LED_CYCLE;
			break;
		default:
			/* static, and modes libratbag can't express */
			led->mode = RATBAG_LED_ON;
			break;
		}

		led->ms = params[5] * 100;
		led->brightness = params[9];
		if (led->mode == RATBAG_LED_CYCLE)
			led->brightness = min(params[9] * 255u / 0x7f, 255u);
		led->color.red = params[10];
		led->color.green = params[11];
		led->color.blue = params[12];
	}

	return 0;
}

static int
cm_read_profile(struct ratbag_profile *profile)
{
	struct ratbag_device *device = profile->device;
	struct ratbag_resolution *resolution;
	struct ratbag_button *button;
	uint8_t perf[CM_REPORT_SIZE];
	uint8_t rate[CM_REPORT_SIZE];
	unsigned int dpis[CM_NUM_DPIS];
	int rc;

	rc = cm_read(device, CM_BLOCK_PERF, 0, perf);
	if (rc)
		return rc;

	rc = cm_read(device, CM_BLOCK_RATE, 0, rate);
	if (rc)
		return rc;

	profile->is_active = true;

	ratbag_profile_set_report_rate_list(profile, cm_report_rates,
					    ARRAY_LENGTH(cm_report_rates));
	profile->hz = 0;
	for (size_t i = 0; i < ARRAY_LENGTH(cm_report_rate_codes); i++) {
		if (rate[4] == cm_report_rate_codes[i])
			profile->hz = cm_report_rates[i];
	}

	for (size_t i = 0; i < CM_NUM_DPIS; i++)
		dpis[i] = CM_DPI_MIN + i * CM_DPI_STEP;

	ratbag_profile_for_each_resolution(profile, resolution) {
		unsigned int idx = resolution->index;

		ratbag_resolution_set_dpi_list(resolution, dpis, CM_NUM_DPIS);
		ratbag_resolution_set_cap(resolution,
					  RATBAG_RESOLUTION_CAP_SEPARATE_XY_RESOLUTION);
		ratbag_resolution_set_resolution(resolution,
						 cm_raw_to_dpi(perf[CM_PERF_DPI_X + idx]),
						 cm_raw_to_dpi(perf[CM_PERF_DPI_Y + idx]));
		resolution->is_active = (idx == perf[CM_PERF_ACTIVE_STAGE]);
		resolution->is_default = resolution->is_active;
	}

	ratbag_profile_for_each_button(profile, button) {
		if (button->index == CM_BUTTON_DPI)
			ratbag_button_enable_action_type(button, RATBAG_BUTTON_ACTION_TYPE_SPECIAL);
		else
			ratbag_button_enable_action_type(button, RATBAG_BUTTON_ACTION_TYPE_BUTTON);
		ratbag_button_enable_action_type(button, RATBAG_BUTTON_ACTION_TYPE_MACRO);
		cm_set_button_from_slots(button);
	}

	return cm_read_leds(profile);
}

static int
cm_write_slot(struct ratbag_device *device, uint8_t index)
{
	struct cm_data *drv_data = ratbag_get_drv_data(device);
	const struct cm_slot *slot = &drv_data->slots[index];
	const uint8_t cmd[] = { CM_OP_WRITE, CM_BLOCK_SLOT, index, 0,
				slot->tag, slot->flags };

	return cm_xfer(device, cmd, sizeof(cmd), NULL);
}

static int
cm_unbind_button(struct ratbag_device *device, unsigned int button)
{
	struct cm_data *drv_data = ratbag_get_drv_data(device);
	int slot, rc;

	while ((slot = cm_find_binding(drv_data, button)) >= 0) {
		drv_data->slots[slot].tag = CM_SLOT_EMPTY_TAG;
		drv_data->slots[slot].flags = CM_SLOT_EMPTY_FLAGS;
		drv_data->slots[slot].keycode = 0;
		rc = cm_write_slot(device, slot);
		if (rc)
			return rc;
	}

	return 0;
}

/*
 * Works out what a button's requested action needs: -1 for the factory
 * function, otherwise the slot whose stored key is wanted. Returns a
 * negative errno for actions this device can't do.
 */
static int
cm_button_target(struct ratbag_button *button, int *slot_out)
{
	struct ratbag_device *device = button->profile->device;
	struct cm_data *drv_data = ratbag_get_drv_data(device);
	struct ratbag_button_action factory;
	unsigned int key, modifiers;
	int slot;

	cm_factory_action(button->index, &factory);
	if (ratbag_button_action_match(&button->action, &factory)) {
		*slot_out = -1;
		return 0;
	}

	if (button->action.type == RATBAG_BUTTON_ACTION_TYPE_MACRO &&
	    ratbag_action_keycode_from_macro(&button->action, &key, &modifiers) > 0 &&
	    modifiers == 0 &&
	    (slot = cm_find_slot_for_key(drv_data, key)) >= 0) {
		*slot_out = slot;
		return 0;
	}

	log_error(device->ratbag,
		  "coolermaster_mm720: button %u can only perform its factory function "
		  "or a key already stored on the mouse\n", button->index);
	return -EINVAL;
}

static int
cm_write_buttons(struct ratbag_profile *profile)
{
	struct ratbag_device *device = profile->device;
	struct cm_data *drv_data = ratbag_get_drv_data(device);
	struct ratbag_button *button;
	int targets[CM_NUM_BUTTONS];
	int rc;

	/* validate everything before touching the device */
	ratbag_profile_for_each_button(profile, button) {
		targets[button->index] = -1;
		if (!button->dirty)
			continue;
		rc = cm_button_target(button, &targets[button->index]);
		if (rc)
			return rc;
	}

	ratbag_profile_for_each_button(profile, button) {
		int slot = targets[button->index];

		if (!button->dirty)
			continue;

		rc = cm_unbind_button(device, button->index);
		if (rc)
			return rc;

		if (slot < 0)
			continue;

		/* the slot's previous button loses it and falls back to its factory function */
		drv_data->slots[slot].tag = CM_SLOT_TAG_BUTTON | button->index;
		rc = cm_write_slot(device, slot);
		if (rc)
			return rc;
	}

	/* bring every button in line with the slot table */
	ratbag_profile_for_each_button(profile, button)
		cm_set_button_from_slots(button);

	return 0;
}

static int
cm_write_resolutions(struct ratbag_profile *profile)
{
	struct ratbag_device *device = profile->device;
	struct ratbag_resolution *resolution;
	uint8_t perf[CM_REPORT_SIZE];
	int rc;

	rc = cm_read(device, CM_BLOCK_PERF, 0, perf);
	if (rc)
		return rc;

	ratbag_profile_for_each_resolution(profile, resolution) {
		unsigned int idx = resolution->index;

		perf[CM_PERF_DPI_X + idx] = cm_dpi_to_raw(resolution->dpi_x);
		perf[CM_PERF_DPI_Y + idx] = cm_dpi_to_raw(resolution->dpi_y);
		if (resolution->is_active)
			perf[CM_PERF_ACTIVE_STAGE] = idx;
	}

	perf[0] = CM_OP_WRITE;

	return cm_xfer(device, perf, sizeof(perf), NULL);
}

static int
cm_write_report_rate(struct ratbag_profile *profile)
{
	uint8_t cmd[] = { CM_OP_WRITE, CM_BLOCK_RATE, 0, 0, 0 };

	for (size_t i = 0; i < ARRAY_LENGTH(cm_report_rates); i++) {
		if (profile->hz == cm_report_rates[i])
			cmd[4] = cm_report_rate_codes[i];
	}

	if (!cmd[4]) {
		log_error(profile->device->ratbag,
			  "coolermaster_mm720: unsupported report rate %u\n", profile->hz);
		return -EINVAL;
	}

	return cm_xfer(profile->device, cmd, sizeof(cmd), NULL);
}

static int
cm_write_led(struct ratbag_device *device, struct ratbag_led *led)
{
	uint8_t mode_cmd[] = { CM_OP_WRITE, CM_BLOCK_LED_MODE, 0, 0, CM_LED_OFF };
	uint8_t params[CM_REPORT_SIZE];
	unsigned int speed = 0, brightness = led->brightness;
	int rc;

	switch (led->mode) {
	case RATBAG_LED_OFF:
		return cm_xfer(device, mode_cmd, sizeof(mode_cmd), NULL);
	case RATBAG_LED_ON:
		mode_cmd[4] = CM_LED_STATIC;
		break;
	case RATBAG_LED_BREATHING:
		mode_cmd[4] = CM_LED_BREATHING;
		speed = min(max(led->ms / 100, 0x26u), 0x3cu);
		break;
	case RATBAG_LED_CYCLE:
		mode_cmd[4] = CM_LED_CYCLE;
		speed = min(max(led->ms / 100, 0x1eu), 0x32u);
		brightness = brightness * 0x7f / 255;
		break;
	default:
		return -EINVAL;
	}

	rc = cm_xfer(device, mode_cmd, sizeof(mode_cmd), NULL);
	if (rc)
		return rc;

	/* layout as used by OpenRGB's CMMMController */
	memset(params, 0xff, sizeof(params));
	params[0] = CM_OP_WRITE;
	params[1] = CM_BLOCK_LED_PARAMS;
	params[2] = 0;
	params[3] = 0;
	params[4] = mode_cmd[4];
	params[5] = speed;
	params[6] = led->mode == RATBAG_LED_BREATHING ? 0x20 : 0x00;
	params[9] = min(brightness, 255u);
	params[10] = led->color.red;
	params[11] = led->color.green;
	params[12] = led->color.blue;
	params[13] = 0;
	params[14] = 0;
	params[15] = 0;

	return cm_xfer(device, params, sizeof(params), NULL);
}

static int
cm_commit(struct ratbag_device *device)
{
	struct ratbag_profile *profile;
	struct ratbag_resolution *resolution;
	struct ratbag_led *led;
	bool resolutions_dirty = false, buttons_dirty = false;
	struct ratbag_button *button;
	int rc;

	rc = cm_handshake(device);
	if (rc)
		return rc;

	ratbag_device_for_each_profile(device, profile) {
		if (!profile->dirty)
			continue;

		ratbag_profile_for_each_button(profile, button)
			buttons_dirty |= button->dirty;
		if (buttons_dirty) {
			rc = cm_write_buttons(profile);
			if (rc)
				return rc;
		}

		ratbag_profile_for_each_resolution(profile, resolution)
			resolutions_dirty |= resolution->dirty;
		if (resolutions_dirty) {
			rc = cm_write_resolutions(profile);
			if (rc)
				return rc;
		}

		if (profile->rate_dirty) {
			rc = cm_write_report_rate(profile);
			if (rc)
				return rc;
		}

		ratbag_profile_for_each_led(profile, led) {
			if (!led->dirty)
				continue;
			rc = cm_write_led(device, led);
			if (rc)
				return rc;
		}
	}

	return cm_save(device);
}

static int
cm_test_hidraw(struct ratbag_device *device)
{
	return ratbag_hidraw_get_usage_page(device, 0) == 0xff00;
}

static int
cm_probe(struct ratbag_device *device)
{
	struct cm_data *drv_data;
	struct ratbag_profile *profile;
	int rc;

	rc = ratbag_find_hidraw(device, cm_test_hidraw);
	if (rc)
		return rc;

	drv_data = zalloc(sizeof(*drv_data));
	ratbag_set_drv_data(device, drv_data);

	rc = cm_handshake(device);
	if (rc)
		goto err;

	rc = cm_read_slots(device);
	if (rc)
		goto err;

	ratbag_device_init_profiles(device, CM_NUM_PROFILES, CM_NUM_RESOLUTIONS,
				    CM_NUM_BUTTONS, CM_NUM_LEDS);

	ratbag_device_for_each_profile(device, profile) {
		rc = cm_read_profile(profile);
		if (rc)
			goto err;
	}

	return 0;

err:
	free(drv_data);
	ratbag_set_drv_data(device, NULL);
	ratbag_close_hidraw(device);
	return rc;
}

static void
cm_remove(struct ratbag_device *device)
{
	ratbag_close_hidraw(device);
	free(ratbag_get_drv_data(device));
}

struct ratbag_driver coolermaster_mm720_driver = {
	.name = "Cooler Master MM720",
	.id = "coolermaster_mm720",
	.probe = cm_probe,
	.remove = cm_remove,
	.commit = cm_commit,
};
