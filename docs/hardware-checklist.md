# First test on real hardware

This version has never run on the boards. Work through this list in order. Each step says what to do, where to look, what is normal and what to change if it is not.

"C6" is the main board, "S3" is the radio board. To see the **serial log** (the text a board prints over USB):

```bash
python3 -m serial.tools.miniterm PORT 115200
```

Quit with `Ctrl+]`. Serial logs can contain your Wi-Fi password (first start), network names, device addresses and cell tower numbers. Do not post them as they are.

After a change to a constant, run `./test/run_host_tests.sh`, then build and flash again. Some tests depend on these values.

Where a step needs a number that nothing prints, it says so. Then add a temporary log line, and remove it afterwards.

## 1. The C6 starts and stays up

- **Do:** flash the C6 and get the page password (see "First use" in the README). Open the serial log. Press BOOT, join `Aether-XXXX`, open `http://192.168.4.1/`, close the page. Do this ten times over an hour.
- **Look:** serial log and the light.
- **Normal:** green breathing light, blue while the page is open. No `Guru Meditation`, no `stack overflow`, no restarts. On the very first start, error lines about LittleFS followed by `formatting` are expected (you may miss them).
- **If not:** for `stack overflow in task main`, raise `CONFIG_ESP_MAIN_TASK_STACK_SIZE` in `sdkconfig.defaults`; for the Bluetooth host task, `CONFIG_BT_NIMBLE_HOST_TASK_STACK_SIZE`. Other tasks set their size where they are created (search for `xTaskCreate` in `main/`). After a change in `sdkconfig.defaults`, run `idf.py set-target esp32c6` again.
- **Start over:** `python3 -m esptool --chip esp32c6 -p PORT erase-region 0x9000 0x6000` erases all saved settings. The next start makes a new password.

## 2. The S3 is connected, and both radios work

- **First unplug the C6.** Never have USB in both boards while the `5V` wire is connected. Use USB on one board only (it powers both), or remove the `5V` wire if you need both logs at once.
- **Do:** flash the S3, wire the boards, power them from one USB cable, open the page.
- **Look:** card "Aether RF Symbiosis".
- **Normal:** the badge says `RX-only` (not `offline`). "Rx / CRC Err": the first number grows, the second stays near 0. In Silent Sensor, the S3's serial log shows no line starting with `$TX`.
- **If not:** `offline` means wiring or power. Check TX goes to RX, and `GND`. Many CRC errors: shorten the wires.
- **Then, the radio test:** choose "Privacy Cloak", press "RF Self-Test" and "Bistatic Ping", close the page, wait 1 minute, press BOOT. Read both results. **Normal:** "Passed: both radios work" and "Good". "Partly": put the antennas apart from metal and try again. "no answer from the S3": check the wire from the C6 to the S3. Afterwards, choose "Silent Sensor" again.

## 3. Memory

- **Do:** leave both boards on for an hour, open the page.
- **Look:** "Free Heap" on the page. The S3's serial log.
- **Free Heap:** write it down. It should not keep falling. Sending an HTTPS alert needs at least 43 KB free (`TLS_MIN_FREE`), 20 KB of it in one piece (`TLS_MIN_BLOCK`).
- **Normal:** no `SDR/LTE init failed`, no `CFO listening setup failed`, no restarts.
- **The largest free block on the S3 after its first LTE scan** is not printed anywhere. Add a temporary log of `heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)` after the `LTE pass` line in `sentinel_s3/main/main.c`. If LTE stops finding cells after the first pass, look here first.

## 4. The first LTE result

- **Do:** choose your region on the page (LTE Band Region). Leave the boards near a window for 30 minutes.
- **Look:** S3 serial log, and the LTE table on the page.
- **Normal:** `NoModem receive-only LTE + raw-IQ SDR ready`, then `$CELL` lines, `Crystal calibrated: ... ppb`, and after about 14 minutes `LTE pass (...): N cell(s), M carrier(s)`, then one about every 3 minutes. (All times are from a simulation.)
- **If not:** no `$CELL` at all: check the antenna and the region. Much slower than 14 minutes: measure the time per frequency step, per tower and per calibration with temporary log lines around `scan_run` and `measure_crystal` in `sentinel_s3/main/main.c`. The simulation assumes 0.15 s per step and 0.8 s per tower (`test/lte_sched_test.c`, `test/lte_sim.h`). Put your numbers there, and tune `LTE_SCHED_PIECE_MS` and `LTE_SCHED_WINDOW_MS` in `sentinel_s3/main/lte_sched.h`.

## 5. The S3 hears Bluetooth

- **Do:** keep a few Bluetooth devices nearby. Open the page, wait 10 seconds.
- **Look:** "CFO listening", for example `24% · 60/min`. The first number is the share of time it captures.
- **Normal:** about 25 % in quiet air, less in a crowd, and more than 0 per minute. (Estimate from an emulator.)
- **If the share is much lower:** the chip is slower than the estimate. The share is set mostly by processing time, not by a setting. Note the value and report it.
- **If it stays at 0 per minute:** the fast assembly code may be wrong on the real chip. It was only run in an emulator. In `ddc()` in `main/cfo_core.c`, replace the `#ifdef CONFIG_IDF_TARGET_ESP32S3` around the call with `#if 0`, and compare.

## 6. The spectrum and the gain of the S3

This step needs temporary log lines, so it is for somebody who can build the firmware.

- **Do:** close the page. Read the S3 serial log in a quiet place and near a busy router. (With the page open, the C6 transmits right next to the S3.)
- **Look:** lines `$SPEC,2440,80,<peak>,<floor>,...`.
- **Normal:** the floor changes little in a quiet place. It should be well below -65 dBm. A jammer must lift it by 20 dB (`JAM_SDR_MARGIN_DB`) and to at least -65 dBm (`JAM_SDR_MIN_DBM`), so the higher the quiet floor, the fewer jammers are found. No `gain index 60 refused`, no `no capture at`. These dBm values are not calibrated.
- **Gain.** Do this in the order given. The log lines go into `capture()` in `sentinel_s3/main/sdr_spec.c`.
  1. In a quiet place, or with a 50 ohm terminator instead of the antenna, print the noise (root mean square of the samples, in converter steps) at gain index 30 and 60.
  2. With a 40 MHz router 1 m away, then at about -50 dBm, and 802.15.4 sensing switched off on the page: close the page, note floor and peak from the log, and whether index 30 still clips.
  3. Then choose `GAIN_LO`: lower it if index 30 clips; raise it if its noise is above about 2 steps.
- **Also check:** how many dB one gain index step is (compare a steady signal at 30 and 60; the code assumes 1 dB, `GAIN_STEP_DB`). At 2 dB per step, jammers at -40 and -50 dBm are missed. Check the level of a quiet band at index 60, and the slope of the input filter (`LPF_16MHZ`).
- **Sweep time:** time `sdr_spec_sweep` with a temporary log. About 0.3 s is expected. Above 0.35 s, lower `CAPTURES` from 3 to 2.

## 7. No jamming alarm on a quiet day

- **Do:** use Aether for a day at home and on the move, with the page closed.
- **Look:** fast red double blink; "Jam history" on the page; `JAMMING detected` in the C6 serial log.
- **Normal:** nothing. A microwave oven in a place with hardly any Wi-Fi can raise one.
- **If there are alarms,** the history names the band. In `main/jam_core.c`: for "802.15.4" raise `JAM_ED_MARGIN_DB`; for "SDR" raise `JAM_SDR_MIN_DBM` or `JAM_SDR_MARGIN_DB`, or lower `JAM_SDR_FLAT_DB`; for "Wi-Fi flood or deauth" raise `JAM_WIFI_FLOOD_MIN` (many management frames) or `JAM_WIFI_DEAUTH_MIN` (disconnect frames).
- **Also check** how often the C6 fails to measure energy: add a temporary counter in `measure_energy()` in `main/decoys_154.c`. If many measurements fail, jam detection relies on less.
- **Never test with a jammer.** Using one is illegal in most countries.

## 8. Followers

- **Do:** take a second Bluetooth device (an old phone or a tag of your own). Switch it off, or leave it far away. If it is listed under "Trusted devices", remove it there. Then restart Aether once, with the device still off. Press "I'm safe", close the page and stay at home for at least 5 minutes. Open the page: the note under the button must no longer say "Learning devices". Press "Record next walk" and close the page. Only now switch the second device on, take it along, and walk for 30 minutes through changing places. Do not restart Aether during the test: after every start it trusts close devices for 3 minutes.
- **Look:** "Threat Radar" and the replay: `tools/replay.sh aether-walk.bin`.
- **Normal:** the second device is flagged after a few minutes of walking. Your own learned devices and fixed devices you pass are not.
- **If not:** try `--persist`, `--close` and `--scene` on the recording until it fits. Then set `persist_scenes`, `rssi_close` and `scene_ms` in `dc_init()` in `main/detect_core.c`.
- **Address changes:** if your own phone is flagged after it changes its address, note whether "CFO listening" shows hits. The limits for following a new address are `LINK_SIGMA_HZ` and `LINK_RSSI_DB` in the same file.
- **Towers:** false tower flags while you stand still or drive: note the flag from the replay. The thresholds are the `LTE_` constants at the top of `main/lte_guard.c`.

- **Same place or not:** Aether now asks the Wi-Fi access points first. Stay at home for an hour while people pass by: nothing may be flagged. The thresholds are at the top of `main/place_core.c`.

## 9. Find it, make it ring (with a tag of your own)

- **Do:** leave the tag away from its phone until it counts as separated (an AirTag can take hours) and until it is on the radar. Tap it, press "Find it", close the page, walk towards it and away.
- **Look:** the light.
- **Normal:** white flashes, clearly faster next to the tag than two rooms away.
- **If not:** set `FIND_FAR_DBM` and `FIND_NEAR_DBM` in `main/find_core.h` to the levels that the radar shows far away and next to it.
- **Then:** open the page, tap the tag, "Make it ring", close the page, wait a minute, open it again. **Normal:** the tag plays, and the page says that it took the request.
- **If not:** note the text on the page and the `aether-ring` lines of the serial log. Check that "Free Heap" is as before, that devices are still seen afterwards, and that a paired phone comes back.

## 9a. Around you (with a Wi-Fi camera of your own)

- **Do:** connect the camera to a 2.4 GHz network and watch its picture on a phone. Leave the page of Aether closed for 5 minutes in the same room, then open it.
- **Look:** "Around you" on the page.
- **Normal:** your router is among the access points, with its name. The camera is near the top of the other devices, with that network's name (compare the address with the one in the router's list) and clearly more KB than an idle device.
- **Then:** press "Find it" at the camera, close the page and walk. **Normal:** white flashes within a few seconds, faster next to the camera. Do the same with the router.
- **If the camera is missing or has few KB:** check that it is not on 5 GHz. Set the router to 20 MHz channel width and try again: if that helps, note it.
- **Also check:** the picture still running, repeat step 7 (no jamming alarm), and look at the serial log for a watchdog message or a restart.

## 10. Alerts over Wi-Fi (if you use them)

- **Do:** fill in the webhook, network name and password, save, press "Send test alert", close the page.
- **Look:** the message on your phone, "Last webhook alert" on the page, the C6 serial log (`joining on channel ... only`, `alert POST failed`, `not enough memory for HTTPS`).
- **Normal:** the message arrives within a minute or two.
- **If not:** `join not started` or `joining with a scan`: note it, with the channel. `not enough memory`: compare with `TLS_MIN_FREE` and `TLS_MIN_BLOCK` in `main/remote_alert.c`, and note "Free Heap". Slow networks: `ALERT_CONNECT_MS` and `ALERT_POST_MS` in `main/alert_core.h`.
- **Also check:**
  - a router on channel 13, if your country allows it (the code for channels above 11 is in `main/wifi_uplink.c`)
  - the router's device list: Aether should show an address that is not the chip's own, the same each time
  - pressing BOOT while an alert is being sent: the page should start in about a second
  - the free memory while an alert is sent: nothing prints it, so add a temporary log of `esp_get_minimum_free_heap_size()` before and after `esp_http_client_perform` in `main/remote_alert.c`. If it drops, the second value is the lowest point while sending
  - with a Wi-Fi monitor, if you have one: what Aether calls out before it joins, and on which channels
  - that Aether senses normally afterwards

## 11. Phone companion (if you use it)

Its pairing security has had no independent review.

- **Do:** switch it on, save, "Pair a phone", close the page, pair with nRF Connect within 5 minutes, subscribe to the characteristic ending in `0004`.
- **Normal:** the phone asks for the PIN. A wrong PIN fails. Without "Pair a phone" no new phone can pair.
- **Then check:** reconnecting after the phone was away and after a restart, on Android and on iPhone; that "Send test alert" reaches the phone; that your own phone is not flagged as a follower; that devices are still seen after pairing and after "Remove all phones".
- **If pairing fails:** check that the companion is switched on and saved. Remove Aether from the phone's Bluetooth list, press "Pair a phone" again (it makes a new PIN) and close the page. Pairing mode ends after 5 failed tries. Aether remembers 4 phones. A fifth replaces the oldest.
- **If alerts do not arrive:** check that the app is subscribed to `0004`. If messages are cut short, set the app to ask for larger messages (MTU). Note what the C6 serial log says and report it.
- **If a phone can pair without typing the PIN, switch the companion off and report it.**

## 12. Recording, storage and update

- **Do:** note "Free Heap" before the first recording. Record a long walk, download it, replay it. Then update the C6 from its web page with `build/aether.bin`.
- **Look:** the recording line on the page; "Rx / CRC Err"; serial log.
- **Normal:** no "records were lost while the flash was busy", CRC errors stay near 0. The update restarts into the new firmware (`new OTA image booted cleanly`).
- **If records are lost:** note how many, and time the block writes with a temporary log in `main/walk_store.c`. **If CRC errors grow during a recording:** check that your `sdkconfig` has `CONFIG_UART_ISR_IN_IRAM=y`. The space for a recording is `WALK_LIMIT` in `main/walk_store.h`.

## Report what you find

Send the "Installed version" from the page, the step number, what you expected and what happened. Never attach a recording to a public issue: it contains cell tower numbers. Remove `LTE` lines from replay output, and passwords, names, addresses and tower numbers from logs.
