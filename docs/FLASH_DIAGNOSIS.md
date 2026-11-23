# Historical classic ESP32 flash diagnosis

This record is from the retired classic ESP32 on Windows, before the S3 N16R8
replacement. It does not describe the S3 attached to the Pi. Use
[the current upload guide](START_AND_TROUBLESHOOT.md) for the S3.

The connected USB device was identified as CH340 USB serial on COM8
(VID 1A86, PID 7523). The ESP32 reports ESP32-D0WD-V3 revision 3.1.

## Findings from direct tests

1. COM8 initially returned Access denied because the Arduino serial-monitor
   helper was running. That helper was stopped; the sketch editor remained open.
2. esptool 5.1.0, ROM-only mode at 115200 baud, connected to the processor but
   returned Manufacturer `ff`, Device `ffff`, detected flash size Unknown.
3. After the user removed all external wiring and reconnected USB only,
   ROM-only mode with explicit default SPI flash pins returned the same result.
   The reported flash voltage strap was 3.3 V.
4. esptool 5.1.0 with its normal stub reproduced the flash warning and
   Packet content transfer stopped error.
5. Independently, installed esptool 4.5.1 in ROM-only mode returned the same
   `ff` / `ffff` / Unknown flash identification.
6. A 9600-baud connection attempt did not synchronize. This is not evidence
   of a flash repair or of a successful upload.

These tests confirm processor/USB communication, but not working flash access.
The no-stub flash-id command can exit with code 0 even when the flash is
unidentified; examine the actual manufacturer/device/size, not only exit code.

## Next physical check

Use a different USB data cable and a different direct computer USB port with
the bare board. Retry flash identification before any upload. If the same
result persists, inspect board power and flash hardware, or try a replacement
ESP32 Dev Module. A valid flash ID is required before choosing flash size and
partition layout. Do not assume 2 MB from an Arduino menu setting: the previous
IDE configuration selected 2 MB with a default 4 MB partition layout.

Do not erase flash or burn eFuses as a substitute for restoring flash access.
No eFuses, driver installations, firmware safety flags or Windows-wide serial
settings were changed by these diagnostic tests. No new firmware was uploaded.

Reference: https://docs.espressif.com/projects/esptool/en/latest/esp32/troubleshooting.html
