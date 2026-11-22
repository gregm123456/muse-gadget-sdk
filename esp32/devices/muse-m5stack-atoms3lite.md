# M5Stack AtomS3 Lite Voice Thermometer

This headless ESP32-S3 gadget has one front button, an Atomic Voice Base
microphone and speaker, an ENV III SHT30 temperature/humidity sensor, and one
RGB LED. It has no display or PSRAM.

- Hold the front button to record a voice note; release to send it over the
  paired Home Link session. Replies are text in the Muse app. There are no live
  voice calls or spoken replies.
- `sensors.read` reports the latest SHT30 temperature in Celsius and relative
  humidity, each with its age in seconds. A missing or stale value is null.
  The ENV III pressure sensor is not used.
- This sensor is report-only. Do not use its readings to control a thermostat;
  the paired cold-room control plan names its control sensor separately.
- `led.set` accepts only `off`, `blue`, or `red`. The LED is off at boot and
  does not change while recording a voice note.
- Automatic sleep is disabled so scheduled sensor reads and inbound Link
  commands remain reachable while the device is idle.
- The device needs Wi-Fi and its paired Home Link session to deliver voice
  notes. Pair it separately from other gadgets.
- Provision a personal SDK token before pairing. The profile contains no
  token; after flashing, send `>sdk_token=mgst_…` over USB serial and wait for
  `@sdk_token ok` and the restart. Keep the token out of the repository.
- French speech currently produces no transcript. Transcription is server-side;
  there is no firmware language setting.
