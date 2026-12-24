<h1 align="center">
  <img src="docs/assets/banner.svg" width="100%" alt="Aether, a pocket device that listens to the radio around you: the 2.4 GHz band with its Wi-Fi, Bluetooth Low Energy and 802.15.4 channels">
</h1>

<p align="center">
  <a href="#build-and-flash">Build</a> ·
  <a href="#first-use">First use</a> ·
  <a href="#what-it-does">What it does</a> ·
  <a href="#find-it-and-make-it-ring">Find it</a> ·
  <a href="#what-it-does-not-see">What it misses</a> ·
  <a href="docs/limits.md">The numbers</a>
</p>

Aether is a pocket device that listens to the radio around you. It tries to notice when a phone or a tracking tag stays with you, when a drone or an odd cell tower shows up, and when something is jamming the radio. It can also send out fake devices (decoys), so that you are harder to single out. Decoys are off until you turn them on.

> [!WARNING]
> **This version has not run on hardware yet.** The programs that make the decisions are tested on a computer. Both firmware images build. Nothing in this version was measured on the boards. Treat every number as an estimate, and start with [What to test first](#what-to-test-first).

Aether is a helper, not a guarantee. A quiet device does not mean that nobody is following you. Read [the limits](docs/limits.md) before you rely on it.

## Ask it

| You wonder | Aether listens for |
|:--|:--|
| *Is something following me?* | Bluetooth devices, phones searching for Wi-Fi and tracking tags that stay with you |
| *Is that cell tower what it claims?* | LTE towers that are too strong, out of place or travelling with you (needs the S3) |
| *Is there a drone?* | Remote ID, DJI DroneID, and with the S3 video and control links |
| *Is something here recording?* | Camera glasses, police cameras, plate readers, surveillance cameras |
| *Where is that router, or that camera?* | [Every device heard around you, then the way to it](#find-it-and-make-it-ring) |
| *Is this Wi-Fi fake? Is someone jamming?* | Copied network names, and a loud band where Wi-Fi stops arriving |

Each answer is a clue, not a verdict. [What it does](#what-it-does) says how each one works.

## The page

<p align="center">
  <img src="docs/assets/page.png" width="420" alt="The web page on a phone: a radar with three trusted devices and one flagged, above the Around you list with a Find it button for each device">
</p>

<p align="center"><sub>Shown with made-up data. A dot's distance from the middle is signal strength. Its angle means nothing.</sub></p>

## The two boards

| Board | What it does |
|---|---|
| **ESP32-C6 SuperMini** ("C6", the main board) | Listens to Bluetooth Low Energy (also long range), Wi-Fi on 2.4 GHz and 802.15.4 (Zigbee, Thread). Makes the decisions, serves the web page, sends alerts. |
| **Seeed Studio XIAO ESP32S3** with external antenna ("S3", the radio board, optional) | Reads LTE (4G) cell towers, looks at the 2.4 GHz band as a whole, and measures the small frequency error of nearby Bluetooth transmitters. Its code is in `sentinel_s3/`. |

The frequency error helps to recognise a device after it changes its address. Phones change their Bluetooth and Wi-Fi addresses often, to make tracking harder.

The S3 **receives only** on the LTE (cellular) bands. No LTE transmit code may be linked into its firmware, and `sentinel_s3/ism_tx_only.cmake` checks that after every build. On 2.4 GHz the S3 can transmit, only when the posture and the transmit switch allow it (see [What transmits](#what-transmits)).

```mermaid
flowchart LR
    subgraph C6["ESP32-C6 SuperMini"]
        SNIFF["Bluetooth, Wi-Fi, 802.15.4"]
        CORE["Followers, towers, drones, jamming"]
        UI["Web page, alerts"]
    end
    subgraph S3["XIAO ESP32S3"]
        LTE["LTE tower scanner (receive only)"]
        SPEC["2.4 GHz spectrum and frequency error"]
    end
    S3 -- "TX GPIO43 to C6 RX GPIO17" --> C6
    C6 -- "TX GPIO16 to S3 RX GPIO44" --> S3
```

### Wiring (serial link, 115200 baud)

| XIAO ESP32S3 | ESP32-C6 SuperMini |
|---|---|
| `D6` (TX, GPIO43) | `RX` (GPIO17) |
| `D7` (RX, GPIO44) | `TX` (GPIO16) |
| `GND` | `GND` |
| `5V` | `5V` (power **only one** board over USB-C while these are connected) |

> [!CAUTION]
> Never plug USB-C into both boards while their `5V` pins are connected. Remove the `5V` wire first if you want both on USB at once.

## Build and flash

You need Docker, `git`, and Python with `esptool` version 5 (`python3 -m pip install esptool`). Replace `PORT` with the serial port of the board (for example `/dev/ttyACM0` on Linux, `/dev/cu.usbmodem...` on macOS, `COM5` on Windows).

Flash both boards from the same version of this repository. The messages between them change from version to version.

### Main board (C6)

```bash
docker run --rm -v "$PWD":/project -w /project espressif/idf:release-v5.4 \
  bash -lc 'idf.py set-target esp32c6 && idf.py build'

python3 -m esptool --chip esp32c6 -p PORT -b 460800 \
  --before default-reset --after hard-reset write-flash \
  --flash-mode dio --flash-size 4MB --flash-freq 80m \
  0x0 build/bootloader/bootloader.bin \
  0x8000 build/partition_table/partition-table.bin \
  0xf000 build/ota_data_initial.bin \
  0x20000 build/aether.bin
```

**If you built this project before**, your local `sdkconfig` file still has the old settings, and new defaults do not replace them. Create it again with `idf.py set-target esp32c6` (the command above does that). With the old file, the build can stop with an error, or the firmware can run short of memory and lose serial data.

Only the C6 and S3 builds are checked.

### Radio board (S3)

The first command downloads the LTE scanner code that the S3 build needs.

```bash
./sentinel_s3/fetch_vendor.sh

docker run --rm -v "$PWD":/repo -w /repo/sentinel_s3 espressif/idf:v6.1.1 \
  bash -lc 'idf.py -B build set-target esp32s3 && idf.py -B build build'

python3 -m esptool --chip esp32s3 -p PORT -b 460800 \
  --before default-reset --after hard-reset write-flash \
  --flash-mode dio --flash-size 4MB --flash-freq 80m \
  0x0 sentinel_s3/build/bootloader/bootloader.bin \
  0x8000 sentinel_s3/build/partition_table/partition-table.bin \
  0x10000 sentinel_s3/build/sentinel_s3.bin
```

### If you update an older Aether

<details>
<summary>What changes, and how to go back</summary>

- The web page is now part of the firmware. You can update the C6 from its web page: choose `build/aether.bin` under "Firmware Update". The S3 can only be flashed over USB.
- After the new firmware has started cleanly, it removes the old page files. An older firmware that you install on purpose afterwards has no web page. To go back, flash it over USB together with its page files.
- Your settings are kept. Devices learned by an older version count as learned, not as trusted by you.
- Alerts now need the name and password of a Wi-Fi network (see [Alerts](#alerts)).

</details>

## First use

1. At its first start, the C6 makes a password for its own Wi-Fi network. It prints it once in the serial log, usually before you are watching. Read it from the board instead, then delete the file (it holds all saved passwords):

   ```bash
   python3 -m esptool --chip esp32c6 -p PORT read-flash 0x9000 0x6000 nvs.bin
   grep -aoE 'aether-[A-Za-z0-9]{12}' nvs.bin
   rm nvs.bin
   ```

   On Windows, run the last two lines in Git Bash, which comes with `git`. If several lines appear, try each. A password you chose yourself does not match this pattern.

2. Press the **BOOT** button on the C6 once. The light turns blue.
3. Join the Wi-Fi network `Aether-XXXX` with that password, and open `http://192.168.4.1/`.
4. Close the page with "Close and resume sensing", or press BOOT again.

While the page is open, the C6 **does not sense**. The S3 keeps scanning.

<p align="center">
  <img src="docs/assets/lights.svg" width="100%" alt="Status light. Breathing green: normal. Solid blue: the web page is open. Pulsing red and purple: an alert (follower, tower or drone). Fast red double blink: jamming. White flashes: a search is running, faster when closer. Dim violet: the searched device is not heard.">
</p>

While a search is running, see [Find it and make it ring](#find-it-and-make-it-ring).

**"I'm safe"** on the page tells Aether that what is around you now is normal. Press it at home, close the page, and stay where you are. For 3 minutes, devices close to you are learned as yours. Towers are learned for as long, and longer if the S3 has not finished a scan by then (one hour at most). A device that changes its address stays trusted only until the change or a restart, unless Aether can follow it to the new one. After every start Aether also trusts close devices for 3 minutes, for that session only.

## What it does

- **Followers.** A Bluetooth device, or a phone searching for Wi-Fi, that stays close while your surroundings change. Aether notices that your surroundings change, not that you move. Where three or more Wi-Fi access points are in range, they decide whether you are in the same place; elsewhere the devices around you do. While the devices and cell towers around you stay the same, nothing is flagged. In a busy place (café, station), people passing by look like movement, and a device that stays near you can be flagged. Even in a quiet place, a few devices that come and go can be enough.
- **How sure it is.** An alert and the radar say "may be", "likely" or "very likely" following you, and why: how long, through how many moves, away from its owner, getting closer.
- **Tracking tags.** AirTag and other Find My tags, Samsung SmartTag, Tile and Google Find My Device tags are counted by kind, against the number you usually have around you.
- **Cell towers** (needs S3). Flags an unusually strong new tower, a tower whose area code does not fit, and a tower that stays with you across several moves. A fake tower (also called "IMSI catcher" or "Stingray") can look like this. So can an ordinary new tower.
- **Drones.** Remote ID (the identification that many drones broadcast) over Bluetooth and Wi-Fi, DJI DroneID, known drone network names, and with the S3, strong video signals around 2.4 GHz and ELRS remote control links on 2.4 GHz.
- **Recording devices.** Police body cameras, plate readers, street microphones ("sure"), camera glasses, surveillance and action cameras ("likely"), by the maker's number in what they send. Only the sure ones raise an alert, unless you choose otherwise. The maker's number says who made it, not that it records.
- **Fake access points.** An open network that copies the name of a protected one, or a protected network that suddenly shows up open.
- **Jamming.** Someone drowning the 2.4 GHz band so that devices cannot talk.
- **Records.** A list of events with time, export as CSV, GeoJSON, KML, WiGLE CSV, TAK CoT and JSON lines, and a short capture of Wi-Fi management frames (PCAPng). These files can show where you were and what was near you. Do not publish them.

The LTE scanner covers three frequency bands for the region you choose (Europe, North America or Asia-Pacific). While it knows no tower, for example on the first start or in another region, the first complete result takes about 14 minutes (simulation, not measured).

## Find it and make it ring

Tap a device on the "Threat Radar", or pick any device under "Around you".

- **Find it.** Press "Find it" and close the page. The light on Aether flashes white, faster the stronger the signal. Dim violet means that it is not heard right now. Walk slowly and turn around: your body blocks the signal. Sensing goes on. Press BOOT to end; a search also ends 15 minutes after the device was last heard. Recording devices have the same button.
- **Make it ring.** Only for a tag of Apple's or Google's network that is away from its owner. Aether connects to it once the page is closed and asks it to play its sound. The page says how it went when you open it again. **Whoever put the tag there may hear it too. If you do not feel safe, go to a public place or to the police first.** Aether transmits for this, also in Silent Sensor. Samsung and Tile tags are not supported.

**"Around you"** lists what Aether heard in the minutes before you opened the page, for example the router or a Wi-Fi camera in a hotel room. Access points come first, by signal. Then come the other devices, those that sent most first, so a camera that is streaming is near the top. Leave the page closed for a few minutes in the room, then open it. A camera can also be an access point itself. Not being on the list does not mean that there is no camera (see [docs/limits.md](docs/limits.md)). The list is only kept in memory.

Neither was tried with a real tag, and "Around you" was not tried on hardware.

## What transmits

There are four **postures**, chosen at the top of the web page or from a paired phone.

| Posture | Decoys |
|---|---|
| **Silent Sensor** (default) | none |
| **Reactive Cloak** | only while there is a follower, tower or drone alert |
| **Privacy Cloak** | on |
| **Full Crowd** | on, more of them |

In **Silent Sensor**, Aether sends nothing on its own. It still transmits for things that you switched on:

- the **web page**: Aether's own Wi-Fi network, named `Aether-XXXX` unless you change it, while the page is open
- the **phone companion**, if on: a Bluetooth advertisement about once a second once a phone is paired
- **alerts over Wi-Fi**, if set up: Aether joins your network for a few seconds to send them
- **"Make it ring"**: a Bluetooth connection to that one tag, for up to about a minute

The S3 does not transmit in Silent Sensor. In Privacy Cloak and Full Crowd it sends Bluetooth decoys on 2.4 GHz (2402 to 2480 MHz, gain index 10 at most) while the switch "S3 2.4 GHz ISM TX" is on; in Reactive Cloak only during an alert. The two radio tests on the page ("Bistatic Ping", "RF Self-Test") also transmit; they are refused in Silent Sensor.

With jamming detected and "Adaptive RF Coexistence" on, decoys pause.

"ESP-NOW Swarm Mode" (off by default) lets several Aethers share reports and decoy identities. It transmits too, but not in Silent Sensor. Its default key is public, so set your own.

## Alerts

Off by default. Aether can send alerts two ways.

**To a web address (webhook).** For example a topic on ntfy.sh, or Slack or Discord. On the page, switch on "Remote alerting", enter the address, the name of your home network or phone hotspot (2.4 GHz, with a password, not hidden) and its password. Save, then "Send test alert", then close the page. Aether waits until it hears that network, joins, sends, and leaves. It does not sense Wi-Fi during that time. Use `https`. Certificate dates are not checked, because Aether has no clock. Waiting alerts are lost on a restart.

**To your phone over Bluetooth (the companion).** Off by default. **The pairing security of this companion has had no independent review.** Switch on "Phone companion over Bluetooth", save, press "Pair a phone", note the PIN, and close the page. Pairing is open for 5 minutes. Use a Bluetooth app such as nRF Connect, and subscribe to the characteristic whose ID ends in `0004`. The phone can also read the status and change the posture. No phone or app was tested.

## Walk recording and replay

A recording lets you check the detection thresholds on a computer, with what your device really saw.

1. On the page, press "Record next walk", then close the page. Recording starts a few seconds later.
2. Walk. Press BOOT when you are done: opening the page ends the recording. The page says how long a recording can be.
3. Press "Download recording".
4. On a computer with a C compiler, in this repository: `tools/replay.sh aether-walk.bin`. It prints what the detection decided and when. Try other thresholds with `--persist N` (moves a follower must stay through, default 3), `--close DBM` (signal level that counts as close, default -70) and `--scene MS` (length of one time window, default 45000). A replay shows only the links between changing addresses that the device made on the walk. Other link thresholds cannot be tried in a replay.

Device addresses in the file are scrambled. **The file contains cell tower numbers, which show where you were. It also contains the towers of the place where you last pressed I'm safe, usually your home. Crystal offsets are stored in clear and can partly identify a device across recordings. Never attach the file to a public issue.**

To report a problem, send: the "Installed version" from the page, the posture, what happened and what you expected, and the replay output **without its `LTE` lines**. Serial logs can contain the Wi-Fi password of the first start, network names, device addresses and tower numbers. Remove those before you share a log.

## What it does not see

The short list. [docs/limits.md](docs/limits.md) has the numbers.

- Nothing on 5 GHz or 6 GHz Wi-Fi, nothing on 433, 868 or 915 MHz, no 5.8 GHz drone video, no classic Bluetooth.
- Of cellular, only LTE towers on the chosen bands. No 2G, 3G or 5G.
- A tracker that uses the mobile network (a GPS tracker with a SIM card) is invisible.
- A device that sends nothing is invisible. So is a phone with Bluetooth off that is not searching for Wi-Fi.
- It does not know the direction of anything.
- It can raise false alarms: somebody on the same train, a neighbour's device while people pass by, your own second phone, a new cell tower.

## What to test first

Nobody has run this version on the boards. Test in this order. Each step is written out in [docs/hardware-checklist.md](docs/hardware-checklist.md), with what to change if it differs.

1. The C6 starts, stays up, and opens its web page.
2. The S3 is connected, and the RF Self-Test passes (in Privacy Cloak, then back to Silent).
3. Free memory, and no error lines on the S3.
4. The first LTE result arrives.
5. The S3 hears Bluetooth devices ("CFO listening" on the page).
6. No jamming alarm on a quiet day.
7. A recorded walk, to check follower detection.
8. "Find it" and "Make it ring", with a tag of your own.
9. Alerts and the phone companion, if you use them.

## Tests on a computer

The detection code is plain C without any chip code, so it runs on a computer. It needs a C compiler; `node` is used for the web page test and skipped if missing.

```bash
./test/run_host_tests.sh
```

`python3 tools/check_ids.py` downloads the public lists of maker numbers (IEEE and Bluetooth SIG) and checks every number that Aether goes by against them.

`tools/s3_core_test.sh` runs the S3's fast signal code in an emulator (needs Docker).

## Messages between the boards

<details>
<summary>The serial protocol, message by message</summary>

Defined in `main/sentinel_proto.{h,c}`, used by both. One line each, `$<text>*<CRC>`, where the CRC is a 4-digit checksum (CRC-16/CCITT-FALSE).

| Direction | Message | Meaning |
|---|---|---|
| S3 to C6 | `HB` | alive, every 2 s: calibration, temperature, counters |
| | `CELL` | one LTE tower |
| | `SCAN` | one LTE scan is complete |
| | `SPEC` | one look at the 2.4 GHz band |
| | `CFO` | frequency error of one Bluetooth device |
| | `VTX` | a video or remote control signal |
| | `TX` | the S3 transmitted, or announces a decoy address so the C6 ignores it |
| C6 to S3 | `CMD,POSTURE` | what may be transmitted; expires after 10 s |
| | `CMD,REGION` | which LTE bands to scan |
| | `CMD,SCAN_LTE`, `CMD,SCAN_SPEC` | scan now |
| | `CMD,SAFE` | "I'm safe" was pressed |
| | `CMD,BISTATIC`, `CMD,SELFTEST` | the two radio tests |

</details>

## Acknowledgments

The optional `sentinel_s3/` firmware uses:

- [`jonathanmuller/NoModem`](https://github.com/jonathanmuller/NoModem) (AGPL-3.0): the LTE cell scanner (`esp_sdr`, `lte_phy`, `board_xtal`).
- [`ESPARGOS/esp-sdr`](https://github.com/ESPARGOS/esp-sdr) (GPL-3.0): raw radio capture on the ESP32-S3.

## License

- The C6 firmware, the shared C modules, the tests and the web page are under the [MIT License](LICENSE).
- The `sentinel_s3/` firmware links `NoModem` (AGPL-3.0) and `esp-sdr` (GPL-3.0), so a binary of it that you pass on falls under those licenses.
