/**
 * Enable authenticated Ethernet maintenance service
 *
 * Requires a physically provisioned per-device key and counter on the SD card.
 * No Ethernet MAVLink endpoint is created. Reboot required.
 * @boolean
 * @reboot_required true
 * @group Remote Maintenance
 */
PARAM_DEFINE_INT32(RM_EN, 0);

/**
 * Remote maintenance TCP port
 * @min 1024
 * @max 65535
 * @reboot_required true
 * @group Remote Maintenance
 */
PARAM_DEFINE_INT32(RM_PORT, 15000);

/**
 * Persistent remote maintenance interlock
 *
 * Set and synchronously saved before accepting a maintenance session. Keep set
 * across an application update until the NX supervisor verifies the new image
 * and DDS contract. Clearing this parameter does not clear the runtime latch:
 * a subsequent reboot is required. Never restore parameters during an update.
 * @boolean
 * @group Remote Maintenance
 */
PARAM_DEFINE_INT32(RM_LOCK, 0);
