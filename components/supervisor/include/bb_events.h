#pragma once
/*
 * Event codes of the black box (`bb.events` on /keep, docs/antenna-state-contract.md). One byte
 * each. Codes are never reused; a new event gets the next free code, added at the end, and goes
 * into the contract's table in the same change. The tablet shows a code it does not know as its
 * number.
 */
#include <stdint.h>

enum {
	BB_EV_BOOT_POWER_ON = 1,    /* boot after power-on */
	BB_EV_BOOT_PANIC = 2,       /* boot after panic */
	BB_EV_BOOT_INT_WDT = 3,     /* boot after interrupt watchdog */
	BB_EV_BOOT_TASK_WDT = 4,    /* boot after task watchdog */
	BB_EV_BOOT_BROWNOUT = 5,    /* boot after brownout */
	BB_EV_BOOT_SW = 6,          /* boot after software restart */
	BB_EV_WAKE = 7,             /* wake from deep sleep */
	BB_EV_SAFE_MODE = 8,        /* safe mode entered */
	BB_EV_GNSS_SILENT = 9,      /* GNSS silent */
	BB_EV_GNSS_BACK = 10,       /* GNSS back */
	BB_EV_IMU_SILENT = 11,      /* IMU silent */
	BB_EV_IMU_BACK = 12,        /* IMU back */
	BB_EV_TEMP_HIGH = 13,       /* temperature high */
	BB_EV_TEMP_NORMAL = 14,     /* temperature back to normal */
	BB_EV_HEAP_LOW = 15,        /* free heap low */
	BB_EV_HEAP_BACK = 16,       /* free heap back */
	BB_EV_TABLET_JOINED = 17,   /* tablet joined the Wi-Fi */
	BB_EV_TABLET_LEFT = 18,     /* tablet left the Wi-Fi */
	BB_EV_OTA_RECEIVED = 19,    /* firmware update received, waiting for confirmation */
	BB_EV_OTA_CONFIRMED = 20,   /* firmware update confirmed */
	BB_EV_OTA_ROLLED_BACK = 21, /* firmware update rolled back */
	BB_EV_DEEP_SLEEP = 22,      /* deep sleep entered */
	BB_EV_MOUNT_LEARNED = 23,   /* mount learned */
	BB_EV_MOUNT_DROPPED = 24,   /* mount dropped */
	BB_EV_BOOT_ABORT = 25,      /* boot after abort */
	BB_EV_BOOT_OTHER = 26,      /* boot after other reset */
	BB_EV_END                   /* one past the last code */
};

/* The event's meaning, as in the contract's table; "?" for a code not in it. Plain C. */
const char *bb_event_name(uint8_t code);

/*
 * Records an event at the current time (components/supervisor/blackbox.c). Any task, not from an
 * ISR. Does nothing before blackbox_boot().
 */
void bb_event(uint8_t code);
